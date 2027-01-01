// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Events and queries gate: contact begin/end streams against
// hand-counted expectations, analytic ray hits on every shape family,
// closest-of-many ordering, casts and overlaps.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/replay.h"
#include "maul3d/shape.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void TestContactEvents(void)
{
    // A ball drops onto the plane: exactly one begin event over the
    // whole approach and rest. A commanded launch upward separates
    // them: exactly one end event.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3ShapeId ballShape = NewSphereShape(world, ball, &sd, &sphere);

    int32_t begins = 0;
    int32_t ends = 0;
    m3ContactBeginEvent firstBegin;
    memset(&firstBegin, 0, sizeof(firstBegin));
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        const m3ContactBeginEvent* ev = m3World_GetContactEvents(world).beginEvents;
        int32_t n = m3World_GetContactEvents(world).beginCount;
        if (n > 0 && begins == 0)
        {
            firstBegin = ev[0];
        }
        begins += n;
        n = m3World_GetContactEvents(world).endCount;
        ends += n;
    }
    CHECK(begins == 1, "one begin event for the landing");
    CHECK(ends == 0, "no end event while resting");
    CHECK(firstBegin.shapeIdA.index1 == floorShape.index1 &&
              firstBegin.shapeIdB.index1 == ballShape.index1,
          "the begin event names the pair in canonical order");
    CHECK(m3Shape_IsValid(world, firstBegin.shapeIdA) &&
              m3Shape_IsValid(world, firstBegin.shapeIdB),
          "event ids are live handles");

    m3Body_SetLinearVelocity(world, ball, (m3Vec3){0.0f, 8.0f, 0.0f});
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        int32_t n = m3World_GetContactEvents(world).endCount;
        ends += n;
    }
    CHECK(ends == 1, "one end event for the launch");

    // Events are transient: a snapshot restore clears them.
    int64_t snapBytes = SnapshotBytes(world);
    void* snap = malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "snapshot writes");
    CHECK(Restore(world, snap, snapBytes), "snapshot restores");
    int32_t n = m3World_GetContactEvents(world).beginCount;
    CHECK(n == 0, "restore clears begin events");
    n = m3World_GetContactEvents(world).endCount;
    CHECK(n == 0, "restore clears end events");
    free(snap);
    m3DestroyWorld(world);
}

static void TestRayHitsEveryFamily(void)
{
    // Analytic hits: one shape of every family at a known place, one
    // ray each, fraction and normal checked by hand.
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();

    bd.position = (m3Pos3){10.0, 0.0, 0.0};
    m3BodyId sphereBody = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    NewSphereShape(world, sphereBody, &sd, &sphere);

    bd.position = (m3Pos3){10.0, 10.0, 0.0};
    m3BodyId boxBody = NewBody(world, &bd);
    NewBoxShape(world, boxBody, &sd, (m3Vec3){1.0f, 1.0f, 1.0f});

    bd.position = (m3Pos3){10.0, 20.0, 0.0};
    m3BodyId capBody = NewBody(world, &bd);
    m3Capsule capsule = {{0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.5f};
    NewCapsuleShape(world, capBody, &sd, &capsule);

    bd.position = (m3Pos3){8.0, 30.0, -2.0};
    m3BodyId meshBody = NewBody(world, &bd);
    m3Vec3 verts[4] = {
        {0.0f, 0.0f, 0.0f}, {4.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 4.0f}, {4.0f, 0.0f, 4.0f}};
    uint16_t tris[6] = {0, 2, 1, 1, 2, 3};
    CHECK(m3Shape_IsValid(world, NewMeshShape(world, meshBody, &sd, verts, 4, tris, 2)),
          "the query mesh builds");

    // Sphere: from the origin along +x, entry at x = 9, fraction 0.45.
    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                        m3DefaultQueryFilter(), &hit);
    CHECK(found, "the sphere ray hits");
    CHECK(hit.fraction > 0.449f && hit.fraction < 0.451f, "sphere entry fraction");
    CHECK(hit.normal.x < -0.99f, "sphere entry normal faces the ray");
    CHECK(hit.point.x > 8.99 && hit.point.x < 9.01, "sphere entry point");

    // Box: entry at x = 9, fraction (9 - 0) / 20.
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 10.0, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction > 0.449f && hit.fraction < 0.451f, "box entry fraction");
    CHECK(hit.normal.x < -0.99f, "box entry normal");

    // Capsule side: entry at x = 9.5.
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 20.0, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction > 0.474f && hit.fraction < 0.476f, "capsule side fraction");

    // Mesh: straight down onto the quad at (10, 30, 0).
    found = m3World_CastRayClosest(world, (m3Pos3){10.0, 35.0, 0.0}, (m3Vec3){0.0f, -10.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction > 0.499f && hit.fraction < 0.501f, "mesh hit fraction");
    CHECK(hit.normal.y > 0.99f, "mesh hit normal is up");

    // A miss stays a miss.
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 50.0, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(!found, "empty space misses");
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){0.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a zero ray misses by contract");
    m3DestroyWorld(world);
}

// The closest casts' contract: each clears hitOut first. A hit fills it and
// returns true; a miss returns false and leaves zeros; a NaN translation
// does too and counts one misuse; a null hitOut misses and counts one.
// Each cast aims at a box below it, away from it, with no hitOut, and
// along a NaN.
static void TestCastHitContract(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId box = NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){2.0f, 0.5f, 2.0f});
    m3Pos3 above = {0.0, 3.0, 0.0};
    m3Vec3 down = {0.0f, -5.0f, 0.0f};
    m3Vec3 up = {0.0f, 5.0f, 0.0f};
    m3Vec3 cube = {0.2f, 0.2f, 0.2f};
    m3Quat still = m3MakeIdentityQuat();
    static const m3Vec3 cloud[2] = {{-0.2f, 0.0f, 0.0f}, {0.2f, 0.0f, 0.0f}};
    m3QueryFilter all = m3DefaultQueryFilter();
    for (int32_t cast = 0; cast < 6; ++cast)
    {
        for (int32_t aim = 0; aim < 4; ++aim)
        {
            m3Vec3 t = aim == 1 ? up : (aim == 3 ? (m3Vec3){0.0f, NAN, 0.0f} : down);
            // A stale hit the cast must not leave behind.
            m3CastHit hit = {{77u, 5u}, {1.0, 2.0, 3.0}, {4.0f, 5.0f, 6.0f}, 0.25f, 9, 7};
            const m3CastHit zero = {0};
            m3CastHit* out = aim == 2 ? NULL : &hit;
            uint64_t misuse = m3World_GetCounters(world).misuseCount;
            bool found = false;
            switch (cast)
            {
            case 0:
                found = m3World_CastRayClosest(world, above, t, all, out);
                break;
            case 1:
                found = m3World_CastSphereClosest(world, above, 0.2f, t, all, out);
                break;
            case 2:
                found =
                    m3World_CastCapsuleClosest(world, above, cloud[0], cloud[1], 0.1f, t, all, out);
                break;
            case 3:
                found = m3World_CastBoxClosest(world, above, cube, still, t, all, out);
                break;
            case 4:
                found = m3World_CastHullClosest(world, above, cloud, 2, t, all, out);
                break;
            default:
                found = m3World_CastMover(world, above, 0.3f, 0.2f, t, out);
                break;
            }
            uint64_t counted = m3World_GetCounters(world).misuseCount - misuse;
            bool ok = false;
            if (aim == 0)
            {
                ok = found && hit.shapeId.index1 == box.index1 && hit.fraction > 0.0f &&
                     hit.fraction < 1.0f && counted == 0u;
            }
            else if (aim == 1 || aim == 3)
            {
                ok = !found && memcmp(&hit, &zero, sizeof(hit)) == 0 &&
                     counted == (aim == 3 ? 1u : 0u);
            }
            else
            {
                ok = !found && counted == 1u;
            }
            if (!ok)
            {
                printf("  cast %d, aim %d: found %d, misuse %d\n", (int)cast, (int)aim, found,
                       (int)counted);
            }
            CHECK(ok, "a hit fills hitOut, a miss or a refusal zeroes it, a null one counts");
        }
    }
    m3DestroyWorld(world);
}

static void TestRayClosestOfMany(void)
{
    // Two spheres on the ray: the nearer one wins; from the other
    // side, the other one wins. Plus the plane pass.
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();

    bd.position = (m3Pos3){5.0, 0.0, 0.0};
    m3BodyId nearBody = NewBody(world, &bd);
    m3Sphere s1 = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3ShapeId nearShape = NewSphereShape(world, nearBody, &sd, &s1);
    bd.position = (m3Pos3){15.0, 0.0, 0.0};
    m3BodyId farBody = NewBody(world, &bd);
    m3ShapeId farShape = NewSphereShape(world, farBody, &sd, &s1);

    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                        m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == nearShape.index1, "the nearer sphere wins");
    found = m3World_CastRayClosest(world, (m3Pos3){20.0, 0.0, 0.0}, (m3Vec3){-20.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == farShape.index1,
          "from the other side the other sphere wins");

    // The infinite plane through the dedicated pass.
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, -2.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 3.0, 0.0}, (m3Vec3){0.0f, -10.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction > 0.499f && hit.fraction < 0.501f, "the plane pass hits");
    m3DestroyWorld(world);
}

static void TestShapeCasts(void)
{
    // A sphere cast toward a wall touches when the SURFACES meet:
    // the fraction accounts for both radii, checked by hand.
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){10.0, 0.0, 0.0};
    m3BodyId wall = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, wall, &sd, (m3Vec3){0.5f, 2.0f, 2.0f});

    // Cast a 0.5-radius sphere from the origin: the box face sits at
    // x = 9.5, the sphere surface leads by 0.5, so centers touch at
    // x = 9.0: fraction 9/20 = 0.45 (minus the slop skin).
    m3CastHit hit = {0};
    bool found =
        m3World_CastSphereClosest(world, (m3Pos3){0.0, 0.0, 0.0}, 0.5f, (m3Vec3){20.0f, 0.0f, 0.0f},
                                  m3DefaultQueryFilter(), &hit);
    CHECK(found, "the sphere cast hits");
    CHECK(hit.fraction > 0.44f && hit.fraction < 0.4505f, "the cast fraction counts both skins");
    CHECK(hit.normal.x < -0.99f, "the cast normal faces the caster");

    // A capsule cast: the lower cap leads; the analytic touch uses
    // the cap's forward surface exactly like the sphere.
    found = m3World_CastCapsuleClosest(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){0.0f, -0.5f, 0.0f},
                                       (m3Vec3){0.0f, 0.5f, 0.0f}, 0.3f,
                                       (m3Vec3){20.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found, "the capsule cast hits");
    CHECK(hit.fraction > 0.45f && hit.fraction < 0.4605f, "the capsule fraction is analytic");

    // Start overlapped: the documented contract is a hit at zero.
    found = m3World_CastSphereClosest(world, (m3Pos3){9.6, 0.0, 0.0}, 0.5f,
                                      (m3Vec3){5.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction == 0.0f, "a start-overlapped cast hits at zero");

    // A cast that misses stays a miss.
    found = m3World_CastSphereClosest(world, (m3Pos3){0.0, 10.0, 0.0}, 0.5f,
                                      (m3Vec3){20.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a clear cast misses");
    m3DestroyWorld(world);
}

// Two boxes at the same place, so every sweep toward them reaches both at
// the same fraction: the closest cast reports the lower shape index. The
// first box is destroyed and made again, so it takes back the lower index
// but enters the tree after the other one, and the tie is met by
// advancing to the fraction the other box already holds. Each body type
// takes the lower index once.
static void TestCastTieGoesToLowerIndex(void)
{
    static const m3Vec3 cube[8] = {
        {-0.2f, -0.2f, -0.2f}, {0.2f, -0.2f, -0.2f}, {-0.2f, 0.2f, -0.2f}, {0.2f, 0.2f, -0.2f},
        {-0.2f, -0.2f, 0.2f},  {0.2f, -0.2f, 0.2f},  {-0.2f, 0.2f, 0.2f},  {0.2f, 0.2f, 0.2f}};
    for (int32_t order = 0; order < 2; ++order)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){3.0, 0.0, 0.0};
        bd.type = order == 0 ? m3_dynamicBody : m3_staticBody;
        m3BodyId a = NewBody(world, &bd);
        bd.type = order == 0 ? m3_staticBody : m3_dynamicBody;
        m3BodyId b = NewBody(world, &bd);
        m3Vec3 half = {0.5f, 0.5f, 0.5f};
        m3ShapeId first = NewBoxShape(world, a, &sd, half);
        m3ShapeId second = NewBoxShape(world, b, &sd, half);
        CHECK(m3DestroyShape(world, first) == m3_success, "the first box goes");
        m3ShapeId again = NewBoxShape(world, a, &sd, half);
        CHECK(again.index1 < second.index1, "the box made again takes back the lower index");
        m3CastHit hit = {0};
        bool found =
            m3World_CastSphereClosest(world, (m3Pos3){0.0, 0.0, 0.0}, 0.25f,
                                      (m3Vec3){6.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        CHECK(found && hit.fraction > 0.0f && hit.shapeId.index1 == again.index1,
              "a sphere cast tied on two boxes reports the lower shape index");
        found = m3World_CastHullClosest(world, (m3Pos3){0.0, 0.0, 0.0}, cube, 8,
                                        (m3Vec3){6.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        CHECK(found && hit.fraction > 0.0f && hit.shapeId.index1 == again.index1,
              "a hull cast tied on two boxes reports the lower shape index");
        m3DestroyWorld(world);
    }
}

static void TestRayStartInsideContract(void)
{
    // The documented family-by-family contract: rays MISS shapes
    // they start inside (front faces only, everywhere).
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();

    bd.position = (m3Pos3){0.0, 0.0, 0.0};
    m3BodyId a = NewBody(world, &bd);
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 1.0f};
    NewSphereShape(world, a, &sd, &ball);
    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){5.0f, 0.0f, 0.0f},
                                        m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a ray starting inside a sphere misses it");

    bd.position = (m3Pos3){10.0, 0.0, 0.0};
    m3BodyId b = NewBody(world, &bd);
    NewBoxShape(world, b, &sd, (m3Vec3){1.0f, 1.0f, 1.0f});
    found = m3World_CastRayClosest(world, (m3Pos3){10.0, 0.0, 0.0}, (m3Vec3){5.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a ray starting inside a hull misses it");

    bd.position = (m3Pos3){20.0, 0.0, 0.0};
    m3BodyId c = NewBody(world, &bd);
    m3Capsule capsule = {{0.0f, -0.5f, 0.0f}, {0.0f, 0.5f, 0.0f}, 0.5f};
    NewCapsuleShape(world, c, &sd, &capsule);
    found = m3World_CastRayClosest(world, (m3Pos3){20.0, 0.0, 0.0}, (m3Vec3){5.0f, 0.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a ray starting inside a capsule misses it");
    m3DestroyWorld(world);
}

static void TestMultiHitSorted(void)
{
    // Two spheres and the floor plane along one ray: three hits,
    // sorted by fraction, and the capacity drop takes the far end.
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){4.0, 4.0, 0.0};
    m3BodyId nearBody = NewBody(world, &bd);
    m3Sphere s1 = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, nearBody, &sd, &s1);
    bd.position = (m3Pos3){8.0, 2.0, 0.0};
    m3BodyId midBody = NewBody(world, &bd);
    NewSphereShape(world, midBody, &sd, &s1);

    // A ray sloping down through both spheres into the floor.
    m3CastHit hits[8];
    int32_t n = m3World_CastRayAll(world, (m3Pos3){0.0, 6.0, 0.0}, (m3Vec3){16.0f, -8.0f, 0.0f},
                                   m3DefaultQueryFilter(), hits, 8);
    CHECK(n == 3, "three hits along the ray");
    CHECK(hits[0].fraction < hits[1].fraction && hits[1].fraction < hits[2].fraction,
          "the hits are sorted by fraction");
    CHECK(hits[2].normal.y > 0.99f, "the last hit is the floor");

    // Capacity two: the FAR hit drops.
    m3CastHit two[2];
    int32_t n2 = m3World_CastRayAll(world, (m3Pos3){0.0, 6.0, 0.0}, (m3Vec3){16.0f, -8.0f, 0.0f},
                                    m3DefaultQueryFilter(), two, 2);
    CHECK(n2 == 3, "a short array still counts every hit");
    CHECK(two[0].fraction == hits[0].fraction && two[1].fraction == hits[1].fraction,
          "the near hits survive the cap");
    m3DestroyWorld(world);
}

static void TestPointAndOverlaps(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){5.0, 2.0, 0.0};
    m3BodyId boxBody = NewBody(world, &bd);
    m3ShapeId boxShape = NewBoxShape(world, boxBody, &sd, (m3Vec3){1.0f, 1.0f, 1.0f});

    // Point containment per family.
    m3ShapeId inBox = m3World_TestPoint(world, (m3Pos3){5.2, 2.3, 0.4}, m3DefaultQueryFilter());
    CHECK(inBox.index1 == boxShape.index1, "the point inside the box finds the box");
    m3ShapeId below = m3World_TestPoint(world, (m3Pos3){100.0, -0.5, 0.0}, m3DefaultQueryFilter());
    CHECK(below.index1 == floorShape.index1, "a point below the floor is inside the half space");
    m3ShapeId nowhere = m3World_TestPoint(world, (m3Pos3){5.0, 8.0, 0.0}, m3DefaultQueryFilter());
    CHECK(nowhere.index1 == 0, "open air contains nothing");

    // Overlaps: the AABB box catches the box, the sphere probes reach.
    m3ShapeId found[8];
    int32_t n = m3World_OverlapAabb(world, (m3WorldAabb){{4.0, 1.0, -1.0}, {6.0, 3.0, 1.0}},
                                    m3DefaultQueryFilter(), found, 8);
    CHECK(n == 1 && found[0].index1 == boxShape.index1, "the AABB overlap finds the box");
    n = m3World_OverlapSphere(world, (m3Pos3){5.0, 4.5, 0.0}, 1.6f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 1 && found[0].index1 == boxShape.index1, "the sphere overlap reaches the box");
    n = m3World_OverlapSphere(world, (m3Pos3){5.0, 4.5, 0.0}, 1.4f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 0, "just out of reach finds nothing");
    n = m3World_OverlapSphere(world, (m3Pos3){0.0, 0.5, 0.0}, 0.6f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 1 && found[0].index1 == floorShape.index1, "the sphere overlap reaches the floor");
    m3DestroyWorld(world);
}

// Whether a small sphere on top of a body and a short ray through its top
// find it: neither reaches a place it was at before.
M3_NODISCARD static bool FoundAt(m3World* world, m3Pos3 center, double top)
{
    m3ShapeId id;
    m3CastHit hit;
    m3Pos3 above = {center.x, center.y + top + 0.01, center.z};
    return m3World_OverlapSphere(world, above, 0.03f, m3DefaultQueryFilter(), &id, 1) == 1 &&
           m3World_CastRayClosest(world, above, (m3Vec3){0.0f, -0.02f, 0.0f},
                                  m3DefaultQueryFilter(), &hit);
}

// Queries find a body where it is: after a step at any speed, a shot across
// a car's front included, after a teleport, a new size and a character's
// moves.
static void TestQueriesFindMovedBodies(void)
{
    const float speeds[] = {1.0f, 5.0f, 30.0f, 300.0f};
    for (int32_t k = 0; k < 8; ++k)
    {
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = k < 4 ? m3_kinematicBody : m3_dynamicBody;
        bd.gravityScale = 0.0f;
        bd.linearVelocity = (m3Vec3){speeds[k % 4], 0.5f * speeds[k % 4], 0.0f};
        m3BodyId car = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        NewBoxShape(world, car, &sd, (m3Vec3){2.0f, 0.5f, 1.0f});
        int32_t missed = 0;
        for (int32_t i = 0; i < 60; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            m3Pos3 p = m3Body_GetPosition(world, car);
            missed += !FoundAt(world, p, 0.5);
            // Across the front, 5 cm behind the bumper.
            m3CastHit hit;
            m3Pos3 from = {p.x + 1.95, p.y, p.z - 5.0};
            missed += !m3World_CastRayClosest(world, from, (m3Vec3){0.0f, 0.0f, 10.0f},
                                              m3DefaultQueryFilter(), &hit);
        }
        CHECK(missed == 0, "queries after a step find a fast body");
        m3DestroyWorld(world);
    }

    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere small = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3Sphere large = {{0.0f, 0.0f, 0.0f}, 2.0f};
    m3ShapeId shape;
    CHECK(m3CreateSphereShape(world, ball, &sd, &small, &shape) == m3_success, "a ball");
    m3Pos3 there = {20.0, 5.0, 0.0};
    m3Body_SetTransform(world, ball, there, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    CHECK(FoundAt(world, there, 0.5), "a teleported body is found at once");
    CHECK(m3Shape_SetSphere(world, shape, &large) == m3_success, "it grows");
    CHECK(FoundAt(world, there, 2.0), "and is found at its new size");

    m3CharacterDef cd = m3DefaultCharacterDef();
    cd.position = (m3Pos3){0.0, 50.0, 0.0};
    m3CharacterId hero;
    CHECK(m3CreateCharacter(world, &cd, &hero) == m3_success, "a character");
    int32_t missed = 0;
    for (int32_t i = 0; i < 20; ++i)
    {
        m3Character_Move(world, hero, (m3Vec3){0.17f, 0.0f, 0.0f});
        missed += !FoundAt(world, m3Character_GetPosition(world, hero), 0.9);
    }
    CHECK(missed == 0, "a character is found after each of its moves");
    m3DestroyWorld(world);
}

// A world restored right after a step in which fast bodies left their boxes
// goes on exactly as the one it came from, queries in between or not.
static void TestMovedBoxesRollBack(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){40.0f, 0.5f, 40.0f});
    for (int32_t i = 0; i < 24; ++i)
    {
        // Two rows that shoot through each other.
        float side = i % 2 == 0 ? 1.0f : -1.0f;
        bd.type = i % 5 == 0 ? m3_kinematicBody : m3_dynamicBody;
        bd.position = (m3Pos3){-12.0 * (double)side, 1.2, (double)(i / 2) - 6.0};
        bd.linearVelocity = (m3Vec3){side * (float)(4 + i), 0.0f, 0.0f};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
    }
    int64_t room = m3World_GetSnapshotSize(world);
    void* image = malloc((size_t)room);
    CHECK(image != NULL, "room for the snapshot");
    for (int32_t i = 0; i < 90 && image != NULL; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        if (i % 9 == 0)
        {
            int64_t bytes = Snapshot(world, image, room);
            CHECK(bytes > 0, "a snapshot after the step");
            CHECK(Restore(twin, image, bytes), "restores");
        }
        else
        {
            (void)m3World_Step(twin, 1.0f / 60.0f, 4);
        }
        CHECK(m3World_Hash(world) == m3World_Hash(twin), "the twin goes the same way");
    }
    free(image);
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

static void TestSensorPassThrough(void)
{
    // A ball falls THROUGH a static sensor box: begin fires on
    // entry, end on exit, and the fall never slows (the free-fall
    // analytic is the no-response proof). The contact streams stay
    // silent for the sensor pair.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, 3.0, 0.0};
    m3BodyId zone = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.isSensor = true;
    CHECK(m3Shape_IsValid(world, NewBoxShape(world, zone, &sd, (m3Vec3){1.0f, 0.5f, 1.0f})),
          "the sensor zone builds");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 6.0, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef bsd = m3DefaultShapeDef();
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    NewSphereShape(world, ball, &bsd, &sphere);

    int32_t sensorBegins = 0;
    int32_t sensorEnds = 0;
    int32_t contactBegins = 0;
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        int32_t n = m3World_GetSensorEvents(world).beginCount;
        sensorBegins += n;
        n = m3World_GetSensorEvents(world).endCount;
        sensorEnds += n;
        n = m3World_GetContactEvents(world).beginCount;
        contactBegins += n;
    }
    CHECK(sensorBegins == 1, "one sensor begin on entry");
    CHECK(sensorEnds == 1, "one sensor end on exit");
    CHECK(contactBegins == 0, "the contact stream stays silent for sensors");
    // Free fall for 1.5 s from rest: y = 6 - 0.5 * 10 * 1.5^2 = -5.25
    // (substep integration lands within a band).
    m3Pos3 p = m3Body_GetPosition(world, ball);
    CHECK(p.y < -5.0 && p.y > -5.6, "the fall never slowed: sensors do not respond");
    m3DestroyWorld(world);
}

static bool SameShapeId(m3ShapeId a, m3ShapeId b)
{
    return a.index1 == b.index1 && a.generation == b.generation;
}

// A ball falls through a static sensor box, built in either order so the
// sensor holds the lower shape index once and the higher once. Every
// sensor event must name the sensor and the ball by role, whatever their
// indexes, and carry the step count from before its step.
static void SensorEventRoles(bool sensorFirst)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, 3.0, 0.0};
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 6.0, 0.0};
    m3ShapeDef zoneDef = m3DefaultShapeDef();
    zoneDef.isSensor = true;
    m3ShapeDef ballDef = m3DefaultShapeDef();
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    m3ShapeId zone = {0, 0};
    m3ShapeId ball = {0, 0};
    for (int32_t k = 0; k < 2; ++k)
    {
        if ((k == 0) == sensorFirst)
        {
            zone = NewBoxShape(world, NewBody(world, &gd), &zoneDef, (m3Vec3){1.0f, 0.5f, 1.0f});
        }
        else
        {
            ball = NewSphereShape(world, NewBody(world, &bd), &ballDef, &sphere);
        }
    }
    CHECK((zone.index1 < ball.index1) == sensorFirst, "the build order sets the indexes");

    int32_t begins = 0;
    int32_t ends = 0;
    bool rolesHold = true;
    bool stepsHold = true;
    uint64_t beginStep = 0;
    uint64_t endStep = 0;
    for (int32_t i = 0; i < 90; ++i)
    {
        uint64_t before = m3World_GetStepCount(world);
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3SensorEvents events = m3World_GetSensorEvents(world);
        for (int32_t e = 0; e < events.beginCount; ++e)
        {
            const m3SensorBeginEvent* ev = &events.beginEvents[e];
            rolesHold = rolesHold && SameShapeId(ev->sensorShapeId, zone) &&
                        SameShapeId(ev->visitorShapeId, ball);
            stepsHold = stepsHold && ev->step == before;
            beginStep = ev->step;
            begins += 1;
        }
        for (int32_t e = 0; e < events.endCount; ++e)
        {
            const m3SensorEndEvent* ev = &events.endEvents[e];
            rolesHold = rolesHold && SameShapeId(ev->sensorShapeId, zone) &&
                        SameShapeId(ev->visitorShapeId, ball);
            stepsHold = stepsHold && ev->step == before;
            endStep = ev->step;
            ends += 1;
        }
    }
    CHECK(begins == 1 && ends == 1, "one sensor begin and one sensor end");
    CHECK(rolesHold, "each sensor event names the sensor and the visitor by role");
    CHECK(stepsHold, "each sensor event carries the step count from before its step");
    CHECK(beginStep > 0 && endStep > beginStep, "the end comes steps after the begin");
    m3DestroyWorld(world);
}

static void TestSensorEventRoles(void)
{
    SensorEventRoles(true);
    SensorEventRoles(false);
}

static void TestSensorSleepAndBullets(void)
{
    // A sensor neither wakes a sleeper nor stops a bullet, and a
    // body asleep INSIDE a sensor holds its begin without an end.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.4, 0.0};
    m3BodyId sleeper = NewBody(world, &bd);
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.4f};
    NewSphereShape(world, sleeper, &sd, &ball);

    // A sensor zone AROUND the resting spot, created before sleep.
    m3BodyDef zd = m3DefaultBodyDef();
    zd.position = (m3Pos3){0.0, 0.5, 0.0};
    m3BodyId zone = NewBody(world, &zd);
    m3ShapeDef zsd = m3DefaultShapeDef();
    zsd.isSensor = true;
    NewBoxShape(world, zone, &zsd, (m3Vec3){2.0f, 1.0f, 2.0f});

    int32_t begins = 0;
    int32_t ends = 0;
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        int32_t n = m3World_GetSensorEvents(world).beginCount;
        begins += n;
        n = m3World_GetSensorEvents(world).endCount;
        ends += n;
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, sleeper);
    CHECK(v.x == 0.0f && v.y == 0.0f && v.z == 0.0f,
          "the body sleeps INSIDE the sensor (overlap wakes no one)");
    CHECK(begins == 1 && ends == 0, "the begin holds through sleep with no end");

    // A bullet crosses a sensor wall without slowing.
    m3BodyDef wd = m3DefaultBodyDef();
    wd.position = (m3Pos3){10.0, 5.0, 0.0};
    m3BodyId wall = NewBody(world, &wd);
    m3ShapeDef wsd = m3DefaultShapeDef();
    wsd.isSensor = true;
    NewBoxShape(world, wall, &wsd, (m3Vec3){0.05f, 2.0f, 2.0f});

    bd.position = (m3Pos3){4.0, 5.0, 0.0};
    bd.linearVelocity = (m3Vec3){200.0f, 0.0f, 0.0f};
    bd.gravityScale = 0.0f;
    bd.enableBullet = true;
    m3BodyId bullet = NewBody(world, &bd);
    m3Sphere small = {{0.0f, 0.0f, 0.0f}, 0.1f};
    NewSphereShape(world, bullet, &sd, &small);

    for (int32_t i = 0; i < 10; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 bp = m3Body_GetPosition(world, bullet);
    CHECK(bp.x > 20.0, "the bullet crosses the sensor wall unimpeded");
    m3DestroyWorld(world);
}

// Coverage: the mesh and plane branches of every cast and
// overlap entry were unexercised (the coverage run named them), so
// this scene points casts at a mesh ramp, a plane, a capsule, and a
// hull, and probes every point-inside family.
static void TestCastsAgainstMeshAndPlane(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.meshCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef md = m3DefaultBodyDef();
    md.position = (m3Pos3){4.0, 1.0, 0.0};
    m3BodyId meshBody = NewBody(world, &md);
    m3Vec3 quad[4] = {
        {-1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 1.0f}};
    uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
    m3ShapeId meshShape = NewMeshShape(world, meshBody, &sd, quad, 4, tris, 2);

    // A sphere cast straight down onto the mesh quad at y = 1:
    // center stops at 1.3, so fraction = (3 - 1.3) / 3.
    m3CastHit hit = {0};
    bool found =
        m3World_CastSphereClosest(world, (m3Pos3){4.0, 4.0, 0.0}, 0.3f, (m3Vec3){0.0f, -3.0f, 0.0f},
                                  m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == meshShape.index1, "the sphere cast hits the mesh");
    CHECK(hit.fraction > 0.895f && hit.fraction < 0.905f, "the mesh cast fraction is analytic");

    // The same cast far from the quad falls through to the plane at
    // y = 0: fraction = (4 - 0.3) / 8.
    found = m3World_CastSphereClosest(world, (m3Pos3){-6.0, 4.0, 0.0}, 0.3f,
                                      (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == floorShape.index1, "the sphere cast hits the plane");
    CHECK(hit.fraction > 0.455f && hit.fraction < 0.4635f, "the plane cast fraction is analytic");

    // A capsule cast onto the plane, and one starting overlapped.
    found = m3World_CastCapsuleClosest(world, (m3Pos3){-6.0, 2.0, 4.0}, (m3Vec3){0.0f, -0.4f, 0.0f},
                                       (m3Vec3){0.0f, 0.4f, 0.0f}, 0.2f,
                                       (m3Vec3){0.0f, -4.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == floorShape.index1, "the capsule cast hits the plane");
    CHECK(hit.fraction > 0.34f && hit.fraction < 0.36f, "the capsule fraction is analytic");
    found = m3World_CastSphereClosest(world, (m3Pos3){-6.0, 0.1, 0.0}, 0.3f,
                                      (m3Vec3){0.0f, -1.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction == 0.0f, "a cast born inside the plane reports zero");

    // A cast that misses everything reports the miss.
    found = m3World_CastSphereClosest(world, (m3Pos3){0.0, 50.0, 0.0}, 0.3f,
                                      (m3Vec3){1.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a cast into open air misses");

    m3DestroyWorld(world);
}

// A cast stops 5 mm short of a plane, less than a float's step from 64 km on: one that lands
// under the plane for that still hits it.
static void TestCastsFromFarAwayMeetThePlane(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &bd), &sd, &floor);
    int32_t boxes = 0;
    int32_t balls = 0;
    for (int32_t i = 0; i < 40; ++i)
    {
        float from = 128000.0f + 90.0f * (float)i;
        m3CastHit hit;
        bool met = m3World_CastBoxClosest(
            world, (m3Pos3){0.0, (double)from, 0.0}, (m3Vec3){0.3f, 0.3f, 0.3f},
            (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}, (m3Vec3){from, -2.0f * from, 0.0f},
            m3DefaultQueryFilter(), &hit);
        boxes += met && hit.normal.y > 0.99f && fabsf(hit.fraction - 0.5f) < 1.0e-5f ? 1 : 0;
        from *= 8.0f;
        met = m3World_CastSphereClosest(world, (m3Pos3){0.0, (double)from, 0.0}, 0.3f,
                                        (m3Vec3){0.0f, -2.0f * from, 0.0f}, m3DefaultQueryFilter(),
                                        &hit);
        balls += met && hit.normal.y > 0.99f && fabsf(hit.fraction - 0.5f) < 1.0e-5f ? 1 : 0;
    }
    CHECK(boxes == 40, "a box cast from 128 km away meets the ground plane");
    CHECK(balls == 40, "a sphere cast from 1,024 km away does as well");
    m3DestroyWorld(world);
}

static void TestOverlapAndInsideFamilies(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.meshCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, ground, &sd, &floor);
    m3Vec3 quad[4] = {
        {-1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 1.0f}};
    uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
    m3BodyDef md = m3DefaultBodyDef();
    md.position = (m3Pos3){6.0, 2.0, 0.0};
    m3BodyId meshBody = NewBody(world, &md);
    m3ShapeId meshShape = NewMeshShape(world, meshBody, &sd, quad, 4, tris, 2);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){-4.0, 1.0, 0.0};
    m3BodyId pillBody = NewBody(world, &bd);
    m3Capsule pill = {{0.0f, -0.5f, 0.0f}, {0.0f, 0.5f, 0.0f}, 0.4f};
    m3ShapeId pillShape = NewCapsuleShape(world, pillBody, &sd, &pill);
    bd.position = (m3Pos3){-8.0, 1.0, 0.0};
    m3BodyId rockBody = NewBody(world, &bd);
    m3Vec3 cloud[6] = {{0.5f, 0.0f, 0.0f},  {-0.5f, 0.0f, 0.0f}, {0.0f, 0.5f, 0.0f},
                       {0.0f, -0.5f, 0.0f}, {0.0f, 0.0f, 0.5f},  {0.0f, 0.0f, -0.5f}};
    m3ShapeId rockShape = NewHullShape(world, rockBody, &sd, cloud, 6);

    // OverlapSphere against the mesh: within a radius of a vertex
    // hits, just beyond misses (the vertex-reach bound).
    m3ShapeId found[8];
    int32_t n = m3World_OverlapSphere(world, (m3Pos3){7.2, 2.0, 1.2}, 0.4f, m3DefaultQueryFilter(),
                                      found, 8);
    CHECK(n == 1 && found[0].index1 == meshShape.index1, "the sphere reach finds the mesh");
    n = m3World_OverlapSphere(world, (m3Pos3){7.2, 2.0, 1.2}, 0.1f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 0, "just out of reach finds nothing");

    // OverlapSphere and OverlapAabb against the plane.
    n = m3World_OverlapSphere(world, (m3Pos3){0.0, 0.2, 0.0}, 0.4f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 1 && found[0].index1 == floorShape.index1, "the sphere reaches the plane");
    n = m3World_OverlapAabb(world, (m3WorldAabb){{-1.0, -0.5, -1.0}, {1.0, 0.5, 1.0}},
                            m3DefaultQueryFilter(), found, 8);
    CHECK(n == 1 && found[0].index1 == floorShape.index1, "the AABB straddles the plane");
    n = m3World_OverlapAabb(world, (m3WorldAabb){{-1.0, 2.0, -1.0}, {1.0, 3.0, 1.0}},
                            m3DefaultQueryFilter(), found, 8);
    CHECK(n == 0, "an AABB above the plane is clear");

    // Point-inside for the remaining families: capsule (cylinder
    // and cap regions), hull, and the mesh open-surface rule.
    m3ShapeId inside = m3World_TestPoint(world, (m3Pos3){-4.0, 1.2, 0.1}, m3DefaultQueryFilter());
    CHECK(inside.index1 == pillShape.index1, "a point in the capsule cylinder is inside");
    inside = m3World_TestPoint(world, (m3Pos3){-4.0, 1.8, 0.0}, m3DefaultQueryFilter());
    CHECK(inside.index1 == pillShape.index1, "a point in the capsule cap is inside");
    inside = m3World_TestPoint(world, (m3Pos3){-4.0, 2.5, 0.0}, m3DefaultQueryFilter());
    CHECK(inside.index1 == 0, "above the capsule is outside");
    inside = m3World_TestPoint(world, (m3Pos3){-8.0, 1.1, 0.1}, m3DefaultQueryFilter());
    CHECK(inside.index1 == rockShape.index1, "a point in the hull is inside");
    inside = m3World_TestPoint(world, (m3Pos3){6.0, 2.0, 0.0}, m3DefaultQueryFilter());
    CHECK(inside.index1 == 0, "a point ON a mesh is outside: meshes are open surfaces");

    m3DestroyWorld(world);
}

// A point far from a voxel chunk lies outside it, on every axis and both
// sides, however far. A point in a filled cell is still inside.
static void TestFarPointsMissVoxels(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    static uint8_t cells[16 * 16 * 16];
    memset(cells, 1, sizeof(cells));
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId chunk = NewVoxelChunkShape(world, ground, &sd, cells, NULL, 0.25f);
    CHECK(m3World_TestPoint(world, (m3Pos3){0.5, 0.5, 0.5}, m3DefaultQueryFilter()).index1 ==
              chunk.index1,
          "a point in a filled cell is inside the chunk");
    static const double far[] = {1.0e10, 3.0e9, -3.0e9, -1.0e10, 1.0e30};
    int32_t outside = 0;
    for (size_t i = 0; i < sizeof(far) / sizeof(far[0]); ++i)
    {
        outside +=
            m3World_TestPoint(world, (m3Pos3){far[i], 0.5, 0.5}, m3DefaultQueryFilter()).index1 == 0
                ? 1
                : 0;
        outside +=
            m3World_TestPoint(world, (m3Pos3){0.5, far[i], 0.5}, m3DefaultQueryFilter()).index1 == 0
                ? 1
                : 0;
        outside +=
            m3World_TestPoint(world, (m3Pos3){0.5, 0.5, far[i]}, m3DefaultQueryFilter()).index1 == 0
                ? 1
                : 0;
    }
    CHECK(outside == 3 * (int32_t)(sizeof(far) / sizeof(far[0])),
          "a far point on any axis is outside the chunk");
    m3DestroyWorld(world);
}

// The point test takes a filter as every other query does: it answers
// with the lowest shape the filter sees that holds the point.
static void TestPointTakesFilter(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){-3.0, 1.0, 4.0};
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.categoryBits = 2u;
    m3ShapeId tagged = NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    sd = m3DefaultShapeDef();
    m3ShapeId plain = NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    m3Pos3 center = {-3.0, 1.0, 4.0};
    CHECK(m3World_TestPoint(world, center, m3DefaultQueryFilter()).index1 == tagged.index1,
          "the default filter sees the lowest shape");
    m3QueryFilter skipTagged = m3DefaultQueryFilter();
    skipTagged.maskBits = ~(uint64_t)2u;
    CHECK(m3World_TestPoint(world, center, skipTagged).index1 == plain.index1,
          "a mask without the first shape's category answers with the next");
    m3QueryFilter none = m3DefaultQueryFilter();
    none.maskBits = 0u;
    CHECK(m3World_TestPoint(world, center, none).index1 == 0, "an empty mask sees nothing");
    m3DestroyWorld(world);
}

// The point test skips a disabled body's shapes, as every other query
// does: it answers with the next shape that holds the point, or none.
static void TestPointSkipsDisabledBodies(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){2.0, 3.0, -1.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3BodyId first = NewBody(world, &bd);
    m3ShapeId firstBall = NewSphereShape(world, first, &sd, &ball);
    m3BodyId second = NewBody(world, &bd);
    m3ShapeId secondBall = NewSphereShape(world, second, &sd, &ball);
    m3Pos3 center = {2.0, 3.0, -1.0};
    CHECK(m3World_TestPoint(world, center, m3DefaultQueryFilter()).index1 == firstBall.index1,
          "the lowest shape that holds the point answers");
    m3Body_Enable(world, first, false);
    CHECK(m3World_TestPoint(world, center, m3DefaultQueryFilter()).index1 == secondBall.index1,
          "a disabled body's shape is skipped for the next one");
    m3Body_Enable(world, second, false);
    m3ShapeId found[2];
    CHECK(m3World_TestPoint(world, center, m3DefaultQueryFilter()).index1 == 0 &&
              m3World_OverlapSphere(world, center, 0.1f, m3DefaultQueryFilter(), found, 2) == 0,
          "with both bodies disabled the point test agrees with the overlap: nothing");
    m3Body_Enable(world, first, true);
    CHECK(m3World_TestPoint(world, center, m3DefaultQueryFilter()).index1 == firstBall.index1,
          "an enabled body's shape answers again");
    m3DestroyWorld(world);
}

// The generic casts. Boxes carry orientation, hulls carry
// their cloud, and every cast keeps the family contracts.
static void TestGenericCasts(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, ground, &sd, &floor);

    // An axis-aligned unit box cast onto the plane: the lower face
    // leads, contact when center reaches 0.5: fraction = 3.5 / 8
    // within the conservative-advance slop band.
    m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    m3CastHit hit = {0};
    bool found =
        m3World_CastBoxClosest(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f}, identity,
                               (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == floorShape.index1, "the box cast hits the plane");
    CHECK(hit.fraction > 0.430f && hit.fraction < 0.440f, "the aligned fraction is analytic");

    // The same box yawed 45 degrees about z: a corner leads, the
    // vertical reach grows to sqrt(2)/2, so contact comes earlier:
    // fraction = (4 - 0.7071) / 8 minus the slop band.
    float s45 = 0.3826834f; // sin(pi/8)
    float c45 = 0.9238795f; // cos(pi/8)
    m3Quat yaw45 = {0.0f, 0.0f, s45, c45};
    found =
        m3World_CastBoxClosest(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f}, yaw45,
                               (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found, "the rotated box cast hits");
    CHECK(hit.fraction > 0.404f && hit.fraction < 0.412f,
          "the rotated fraction shows the leading corner");

    // A tetrahedron cloud cast onto a box target: the cloud's
    // lowest vertex leads.
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){5.0, 1.0, 0.0};
    m3BodyId crateBody = NewBody(world, &bd);
    m3ShapeId crate = NewBoxShape(world, crateBody, &sd, (m3Vec3){1.0f, 1.0f, 1.0f});
    m3Vec3 tetra[4] = {
        {0.0f, -0.4f, 0.0f}, {0.3f, 0.4f, 0.0f}, {-0.3f, 0.4f, 0.3f}, {-0.3f, 0.4f, -0.3f}};
    found = m3World_CastHullClosest(world, (m3Pos3){5.0, 6.0, 0.0}, tetra, 4,
                                    (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == crate.index1, "the hull cast hits the crate");
    // Crate top at y = 2, lowest cloud point 0.4 below base:
    // fraction = (6 - 0.4 - 2) / 8 within the slop band.
    CHECK(hit.fraction > 0.443f && hit.fraction < 0.452f, "the hull fraction is analytic");

    // Start-overlapped and hostile contracts.
    found =
        m3World_CastBoxClosest(world, (m3Pos3){0.0, 0.2, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f}, identity,
                               (m3Vec3){0.0f, -1.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction == 0.0f, "a box born inside the plane reports zero");
    found =
        m3World_CastBoxClosest(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.5f, 0.0f, 0.5f}, identity,
                               (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a flat box misses by contract");
    found = m3World_CastHullClosest(world, (m3Pos3){0.0, 4.0, 0.0}, tetra, 1,
                                    (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a one-point cloud misses by contract (that is a ray)");
    m3Vec3 poisoned[4] = {tetra[0], tetra[1], {NAN, 0.0f, 0.0f}, tetra[3]};
    uint64_t misuse = m3World_GetCounters(world).misuseCount;
    found = m3World_CastHullClosest(world, (m3Pos3){0.0, 4.0, 0.0}, poisoned, 4,
                                    (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found && m3World_GetCounters(world).misuseCount == misuse + 1,
          "a cloud with a non-finite point misses and counts one misuse");
    found =
        m3World_CastBoxClosest(world, (m3Pos3){40.0, 4.0, 40.0}, (m3Vec3){0.5f, 0.5f, 0.5f},
                               identity, (m3Vec3){0.0f, -2.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a cast into open air misses");
    // The float budget under stress: a finite translation whose
    // square overflows float would mint NaN inside the kernels, so
    // every cast path refuses it with a clean miss.
    found = m3World_CastSphereClosest(world, (m3Pos3){0.0, 4.0, 0.0}, 0.5f,
                                      (m3Vec3){1.0e30f, 0.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a planetary sphere cast misses by contract");
    found =
        m3World_CastBoxClosest(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f}, identity,
                               (m3Vec3){0.0f, -1.0e30f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a planetary box cast misses by contract");
    // So does a finite cast shape whose squares overflow, over a box.
    m3BodyDef slabBody = m3DefaultBodyDef();
    m3ShapeDef slabDef = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &slabBody), &slabDef, (m3Vec3){0.5f, 0.5f, 0.5f});
    static const float sizes[4] = {1.0e18f, 1.5e19f, 1.0e25f, 3.0e38f};
    for (int32_t i = 0; i < 4; ++i)
    {
        m3Vec3 ends[2] = {{0.0f, sizes[i], 0.0f}, {1.0f, sizes[i], 0.0f}};
        found = m3World_CastHullClosest(world, (m3Pos3){0.0, 4.0, 0.0}, ends, 2,
                                        (m3Vec3){0.0f, -4.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        found =
            m3World_CastCapsuleClosest(world, (m3Pos3){0.0, 4.0, 0.0}, ends[0], ends[1], 0.1f,
                                       (m3Vec3){0.0f, -4.0f, 0.0f}, m3DefaultQueryFilter(), &hit) ||
            found;
        CHECK(!found, "a cast that lies that far off misses");
    }
    // Of these the areas or the volumes overflow, and not the lengths: a
    // triangle that passes over the box, larger and larger.
    static const float spans[5] = {1.0e6f, 1.0e8f, 1.0e10f, 1.0e13f, 1.0e18f};
    for (int32_t i = 0; i < 5; ++i)
    {
        m3Vec3 plate[3] = {
            {spans[i], 5.0f, 0.0f}, {-spans[i], 5.0f, spans[i]}, {-spans[i], 5.0f, -spans[i]}};
        found = m3World_CastHullClosest(world, (m3Pos3){0.0, 0.0, 0.0}, plate, 3,
                                        (m3Vec3){0.0f, -2.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        CHECK(!found, "a wide plate that ends above the box misses it");
    }
    found = m3World_CastRayClosest(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.0f, -1.0e30f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a planetary ray misses by contract");
    m3CastHit all[4];
    CHECK(m3World_CastRayAll(world, (m3Pos3){0.0, 4.0, 0.0}, (m3Vec3){0.0f, -1.0e30f, 0.0f},
                             m3DefaultQueryFilter(), all, 4) == 0,
          "a planetary all-hits ray reports nothing");
    m3DestroyWorld(world);
}

static void TestOverlapBeyondTwoHundredFiftySix(void)
{
    // 300 static spheres in one box: an overlap query with room for
    // all of them returns all 300 in ascending order, and a smaller
    // array keeps exactly the lowest slots, whatever the tree order.
    enum
    {
        BALLS = 300
    };
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BALLS + 4;
    def.shapeCapacity = BALLS + 4;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId floorShape = NewPlaneShape(world, NewBody(world, &gd), &sd, &floor);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.2f};
    for (int32_t i = 0; i < BALLS; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){(double)(i % 20), 1.0, (double)(i / 20)};
        NewSphereShape(world, NewBody(world, &bd), &sd, &sphere);
    }
    static m3ShapeId all[BALLS + 8];
    int32_t n = m3World_OverlapAabb(world, (m3WorldAabb){{-1.0, 0.5, -1.0}, {21.0, 1.5, 16.0}},
                                    m3DefaultQueryFilter(), all, BALLS + 8);
    bool ascending = true;
    for (int32_t i = 1; i < n; ++i)
    {
        ascending = ascending && all[i - 1].index1 < all[i].index1;
    }
    CHECK(n == BALLS && ascending, "all 300 overlaps come back in ascending order");

    m3ShapeId low[10];
    int32_t k = m3World_OverlapAabb(world, (m3WorldAabb){{-1.0, 0.5, -1.0}, {21.0, 1.5, 16.0}},
                                    m3DefaultQueryFilter(), low, 10);
    CHECK(k == BALLS && low[0].index1 == all[0].index1 && low[9].index1 == all[9].index1,
          "a short array keeps the lowest slots and counts them all");

    // The mover sees the floor plane (the lowest slot, outside the
    // tree) and the ball above it, merged into one ascending list.
    m3MoverPlane planes[8];
    int32_t p = m3World_CollideMover(world, (m3Pos3){0.0, 0.45, 0.0}, 0.2f, 0.3f, 0.05f, planes, 8);
    bool planesAscending = true;
    for (int32_t i = 1; i < p; ++i)
    {
        planesAscending =
            planesAscending && planes[i - 1].shapeId.index1 < planes[i].shapeId.index1;
    }
    CHECK(p >= 2 && planesAscending, "mover planes arrive in ascending shape order");
    CHECK(planes[0].shapeId.index1 == floorShape.index1, "the floor plane comes first");
    m3DestroyWorld(world);
}

// A long, shallow cast or a fast body over a flat grid, mesh or voxel
// floor meets it where its path does, past more pieces than the 64 the
// cast and the sweep once tried in storage order. Each floor is 128 m
// along x; a 0.5 m sphere's path drops 2 m on its way across.
static m3World* LongFloor(int32_t kind, float* topOut)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.maximumLinearSpeed = 1.0e4f;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static float flat[129 * 5];
    static m3Vec3 vertices[129 * 5];
    static uint16_t indices[6 * 128 * 4];
    static uint8_t cells[16 * 16 * 16];
    *topOut = 0.0f;
    if (kind == 0)
    {
        NewHeightFieldShape(world, ground, &sd, flat, 129, 5, 1.0f);
    }
    else if (kind == 1)
    {
        int32_t n = 0;
        for (int32_t z = 0; z < 5; ++z)
        {
            for (int32_t x = 0; x < 129; ++x)
            {
                vertices[z * 129 + x] = (m3Vec3){(float)x, 0.0f, (float)z};
            }
        }
        for (int32_t z = 0; z < 4; ++z)
        {
            for (int32_t x = 0; x < 128; ++x)
            {
                uint16_t v00 = (uint16_t)(z * 129 + x);
                uint16_t v10 = (uint16_t)(v00 + 1);
                uint16_t v01 = (uint16_t)(v00 + 129);
                uint16_t v11 = (uint16_t)(v01 + 1);
                const uint16_t quad[6] = {v00, v11, v10, v00, v01, v11};
                memcpy(&indices[n], quad, sizeof(quad));
                n += 6;
            }
        }
        NewMeshShape(world, ground, &sd, vertices, 129 * 5, indices, n / 3);
    }
    else
    {
        // A checkerboard of 8 m cubes, so its surface holds 128 boxes.
        memset(cells, 0, sizeof(cells));
        for (int32_t z = 0; z < 16; ++z)
        {
            for (int32_t x = 0; x < 16; ++x)
            {
                cells[x + 16 * 16 * z] = (uint8_t)((x + z) % 2 == 0 ? 1 : 0);
            }
        }
        NewVoxelChunkShape(world, ground, &sd, cells, NULL, 8.0f);
        *topOut = 8.0f;
    }
    return world;
}

static void TestLongPathsMeetFarPieces(void)
{
    const char* names[3] = {"grid", "mesh", "voxel"};
    for (int32_t kind = 0; kind < 3; ++kind)
    {
        float top;
        m3World* world = LongFloor(kind, &top);
        // The path drops 2 m. Over the voxel chunk it runs along the
        // diagonal, so its box covers all 128 cubes, and meets a far cube
        // at fraction 0.85.
        float across = kind == 2 ? 120.0f : 0.0f;
        float meet = kind == 2 ? 0.85f : 0.5f;
        m3Pos3 start = {0.5, (double)(top + 0.5f + 2.0f * meet), kind == 2 ? 0.5 : 2.5};
        m3Vec3 path = {kind == 2 ? 120.0f : 100.0f, -2.0f, across};
        m3CastHit cast = {0};
        bool castHit =
            m3World_CastSphereClosest(world, start, 0.5f, path, m3DefaultQueryFilter(), &cast);
        printf("long cast over the %s: hit %d fraction %g\n", names[kind], (int)castHit,
               (double)cast.fraction);
        // The time of impact stops within its 5 mm tolerance of the floor.
        CHECK(castHit && fabsf(cast.fraction - meet) < 5.0e-3f && cast.normal.y > 0.99f,
              "a long shallow cast meets the floor where its path does");

        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = start;
        bd.linearVelocity = m3MulSV3(60.0f, path);
        m3BodyId pellet = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
        NewSphereShape(world, pellet, &sd, &ball);
        (void)m3World_Step(world, 1.0f / 60.0f, 1);
        m3Pos3 at = m3Body_GetPosition(world, pellet);
        printf("fast body over the %s: x %g y %g\n", names[kind], at.x, at.y);
        CHECK(at.y > (double)top + 0.4, "a fast body at a shallow angle stops on the floor");
        m3DestroyWorld(world);
    }
}

// A ray 0.3 m off a unit sphere's center line, or a unit capsule's
// side, meets it with the right normal from any distance a cast takes.
// The quadratic b^2 - a c once lost the normal from 10 km and gave a
// NaN hit from 1e10 m. The hit point moves only by the float
// fraction's resolution, as it does for a box.
static void TestFarRaysKeepTheirNormal(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    NewSphereShape(world, ball, &sd, &sphere);
    bd.position = (m3Pos3){0.0, 0.0, 10.0};
    m3BodyId rod = NewBody(world, &bd);
    m3Capsule capsule = {{0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 1.0f}, 1.0f};
    NewCapsuleShape(world, rod, &sd, &capsule);
    const double across = sqrt(1.0 - 0.09);
    for (int32_t shape = 0; shape < 2; ++shape)
    {
        double worstNormal = 0.0;
        bool hits = true;
        bool points = true;
        for (double d = 10.0; d <= 1.0e17; d *= 10.0)
        {
            m3Pos3 origin = {d, 0.3, shape == 0 ? 0.0 : 10.0};
            m3CastHit hit = {0};
            bool found =
                m3World_CastRayClosest(world, origin, (m3Vec3){(float)(-2.0 * d), 0.0f, 0.0f},
                                       m3DefaultQueryFilter(), &hit);
            hits = hits && found && isfinite(hit.point.x) && isfinite(hit.fraction);
            worstNormal = fmax(worstNormal, fabs((double)hit.normal.x - across) +
                                                fabs((double)hit.normal.y - 0.3) +
                                                fabs((double)hit.normal.z));
            points = points && fabs(hit.point.x - across) <= 1.2e-7 * d + 1.0e-3;
        }
        printf("far rays, %s: worst normal error %.3g\n", shape == 0 ? "sphere" : "capsule",
               worstNormal);
        CHECK(hits, "a far ray hits with a finite point and fraction");
        CHECK(worstNormal <= 1.0e-5, "a far ray keeps its normal");
        CHECK(points, "a far ray's point moves only by the fraction's resolution");
    }
    m3DestroyWorld(world);
}

// A diagonal ray 0.3 m off a unit sphere's center, or a unit capsule's
// axis, keeps its normal within 2 |m| FLT_EPSILON, two float ulps of the
// origin's distance |m| at most, per meter of radius. The origin's offset
// from the shape is a float, so its components are already rounded that
// far, and the closest approach q takes that error. An axis ray rounds q
// only at q's own size, as above; a diagonal one is off by about 1e-3
// at 1e4 m.
static void TestDiagonalFarRaysKeepTheirNormal(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    NewSphereShape(world, ball, &sd, &sphere);
    bd.position = (m3Pos3){0.0, 0.0, 10.0};
    m3BodyId rod = NewBody(world, &bd);
    m3Capsule capsule = {{0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 1.0f}, 1.0f};
    NewCapsuleShape(world, rod, &sd, &capsule);
    const double across = sqrt(1.0 - 0.09);
    for (int32_t shape = 0; shape < 2; ++shape)
    {
        // The sphere's ray runs along (1, 2, 2) / 3; the capsule's across
        // its axis along (3, 4, 0) / 5. Each passes 0.3 m off the center
        // along a unit vector w across the ray.
        const double u[3] = {shape == 0 ? 1.0 / 3.0 : 0.6, shape == 0 ? 2.0 / 3.0 : 0.8,
                             shape == 0 ? 2.0 / 3.0 : 0.0};
        const double w[3] = {shape == 0 ? 2.0 / 3.0 : 0.8, shape == 0 ? -2.0 / 3.0 : -0.6,
                             shape == 0 ? 1.0 / 3.0 : 0.0};
        const double z = shape == 0 ? 0.0 : 10.0;
        double worstRatio = 0.0;
        bool hits = true;
        for (double d = 10.0; d <= 1.0e6; d *= 10.0)
        {
            m3Pos3 origin = {-d * u[0] + 0.3 * w[0], -d * u[1] + 0.3 * w[1],
                             z - d * u[2] + 0.3 * w[2]};
            m3Vec3 path = {(float)(2.0 * d * u[0]), (float)(2.0 * d * u[1]),
                           (float)(2.0 * d * u[2])};
            m3CastHit hit = {0};
            bool found = m3World_CastRayClosest(world, origin, path, m3DefaultQueryFilter(), &hit);
            hits = hits && found && isfinite(hit.fraction);
            const float n[3] = {hit.normal.x, hit.normal.y, hit.normal.z};
            double error = 0.0;
            for (int32_t k = 0; k < 3; ++k)
            {
                error = fmax(error, fabs((double)n[k] - (0.3 * w[k] - across * u[k])));
            }
            worstRatio = fmax(worstRatio, error / (d * (double)FLT_EPSILON));
        }
        printf("diagonal far rays, %s: worst normal error %.3g |m| FLT_EPSILON\n",
               shape == 0 ? "sphere" : "capsule", worstRatio);
        CHECK(hits, "a diagonal far ray hits with a finite fraction");
        CHECK(worstRatio <= 2.0, "a diagonal far ray keeps its normal within 2 |m| FLT_EPSILON");
    }
    m3DestroyWorld(world);
}

// The list calls' outputs: a NULL array with capacity 0 measures the
// total, an array shorter than the total still returns it, and a NULL array
// with a positive capacity or a negative capacity refuses with one misuse.
// One scene for all ten: three balls resting on a floor plane.
typedef struct ListScene
{
    m3World* world;
    m3BodyId floorBody;
    m3ShapeId floor;
    m3BodyId hub; // two shapes and two joints, away from the balls
} ListScene;

typedef int32_t ListCall(const ListScene* scene, void* out, int32_t capacity);

static int32_t ListAabb(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_OverlapAabb(sc->world, (m3WorldAabb){{-3.0, -0.5, -1.0}, {3.0, 1.5, 1.0}},
                               m3DefaultQueryFilter(), (m3ShapeId*)out, capacity);
}

static int32_t ListSphere(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_OverlapSphere(sc->world, (m3Pos3){0.0, 0.5, 0.0}, 2.0f, m3DefaultQueryFilter(),
                                 (m3ShapeId*)out, capacity);
}

static int32_t ListCapsule(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_OverlapCapsule(sc->world, (m3Pos3){0.0, 0.5, 0.0}, (m3Vec3){-1.5f, 0.0f, 0.0f},
                                  (m3Vec3){1.5f, 0.0f, 0.0f}, 0.6f, m3DefaultQueryFilter(),
                                  (m3ShapeId*)out, capacity);
}

static int32_t ListBox(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_OverlapBox(sc->world, (m3Pos3){0.0, 0.5, 0.0}, (m3Vec3){2.0f, 0.6f, 0.6f},
                              m3MakeIdentityQuat(), m3DefaultQueryFilter(), (m3ShapeId*)out,
                              capacity);
}

static int32_t ListHull(const ListScene* sc, void* out, int32_t capacity)
{
    static const m3Vec3 ends[2] = {{-1.5f, 0.0f, 0.0f}, {1.5f, 0.0f, 0.0f}};
    return m3World_OverlapHull(sc->world, (m3Pos3){0.0, 0.5, 0.0}, ends, 2, 0.6f,
                               m3DefaultQueryFilter(), (m3ShapeId*)out, capacity);
}

static int32_t ListRay(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CastRayAll(sc->world, (m3Pos3){-3.0, 0.5, 0.0}, (m3Vec3){6.0f, 0.0f, 0.0f},
                              m3DefaultQueryFilter(), (m3CastHit*)out, capacity);
}

static int32_t ListSweptSphere(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CastSphereAll(sc->world, (m3Pos3){-3.0, 0.5, 0.0}, 0.1f,
                                 (m3Vec3){6.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(),
                                 (m3CastHit*)out, capacity);
}

static int32_t ListSweptCapsule(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CastCapsuleAll(sc->world, (m3Pos3){-3.0, 0.5, 0.0}, (m3Vec3){0.0f, 0.1f, 0.0f},
                                  (m3Vec3){0.0f, -0.1f, 0.0f}, 0.1f, (m3Vec3){6.0f, 0.0f, 0.0f},
                                  m3DefaultQueryFilter(), (m3CastHit*)out, capacity);
}

static int32_t ListSweptBox(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CastBoxAll(sc->world, (m3Pos3){-3.0, 0.5, 0.0}, (m3Vec3){0.1f, 0.1f, 0.1f},
                              (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}, (m3Vec3){6.0f, 0.0f, 0.0f},
                              m3DefaultQueryFilter(), (m3CastHit*)out, capacity);
}

static int32_t ListSweptHull(const ListScene* sc, void* out, int32_t capacity)
{
    static const m3Vec3 ends[2] = {{0.0f, -0.1f, 0.0f}, {0.0f, 0.1f, 0.0f}};
    return m3World_CastHullAll(sc->world, (m3Pos3){-3.0, 0.5, 0.0}, ends, 2,
                               (m3Vec3){6.0f, 0.0f, 0.0f}, m3DefaultQueryFilter(), (m3CastHit*)out,
                               capacity);
}

static int32_t ListMover(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CollideMover(sc->world, (m3Pos3){0.0, 0.5, 1.0}, 0.2f, 0.3f, 1.0f,
                                (m3MoverPlane*)out, capacity);
}

static int32_t ListMoverFiltered(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_CollideMoverFiltered(sc->world, (m3Pos3){0.0, 0.5, 1.0}, 0.2f, 0.3f, 1.0f,
                                        m3DefaultQueryFilter(), (m3MoverPlane*)out, capacity);
}

static int32_t ListBodyContacts(const ListScene* sc, void* out, int32_t capacity)
{
    return m3Body_GetContactData(sc->world, sc->floorBody, (m3ContactData*)out, capacity);
}

static int32_t ListShapeContacts(const ListScene* sc, void* out, int32_t capacity)
{
    return m3Shape_GetContactData(sc->world, sc->floor, (m3ContactData*)out, capacity);
}

static int32_t ListWorldContacts(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_GetContactData(sc->world, (m3ContactData*)out, capacity);
}

static int32_t ListBodies(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_GetBodies(sc->world, (m3BodyId*)out, capacity);
}

static int32_t ListJoints(const ListScene* sc, void* out, int32_t capacity)
{
    return m3World_GetJoints(sc->world, (m3JointId*)out, capacity);
}

static int32_t ListBodyShapes(const ListScene* sc, void* out, int32_t capacity)
{
    return m3Body_GetShapes(sc->world, sc->hub, (m3ShapeId*)out, capacity);
}

static int32_t ListBodyJoints(const ListScene* sc, void* out, int32_t capacity)
{
    return m3Body_GetJoints(sc->world, sc->hub, (m3JointId*)out, capacity);
}

static void TestListOutputs(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    ListScene sc;
    sc.world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    sc.floorBody = NewBody(sc.world, &bd);
    m3Plane plane = {{0.0f, 1.0f, 0.0f}, 0.0f};
    sc.floor = NewPlaneShape(sc.world, sc.floorBody, &sd, &plane);
    bd.type = m3_dynamicBody;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    for (int32_t i = 0; i < 3; ++i)
    {
        bd.position = (m3Pos3){(double)(i - 1), 0.5, 0.0};
        NewSphereShape(sc.world, NewBody(sc.world, &bd), &sd, &ball);
    }
    for (int32_t i = 0; i < 3; ++i)
    {
        (void)m3World_Step(sc.world, 1.0f / 60.0f, 4);
    }
    // Built after the steps, far from every query above.
    bd.type = m3_staticBody;
    bd.position = (m3Pos3){20.0, 20.0, 0.0};
    sc.hub = NewBody(sc.world, &bd);
    NewSphereShape(sc.world, sc.hub, &sd, &ball);
    NewSphereShape(sc.world, sc.hub, &sd, &ball);
    bd.type = m3_dynamicBody;
    for (int32_t i = 0; i < 2; ++i)
    {
        bd.position = (m3Pos3){22.0 + 2.0 * i, 20.0, 0.0};
        m3SphericalJointDef jd = m3DefaultSphericalJointDef();
        jd.bodyIdA = sc.hub;
        jd.bodyIdB = NewBody(sc.world, &bd);
        NewJoint(sc.world, &jd);
    }
    static const struct
    {
        ListCall* call;
        const char* name;
        size_t itemBytes;
    } calls[] = {
        {ListAabb, "OverlapAabb", sizeof(m3ShapeId)},
        {ListSphere, "OverlapSphere", sizeof(m3ShapeId)},
        {ListCapsule, "OverlapCapsule", sizeof(m3ShapeId)},
        {ListBox, "OverlapBox", sizeof(m3ShapeId)},
        {ListHull, "OverlapHull", sizeof(m3ShapeId)},
        {ListRay, "CastRayAll", sizeof(m3CastHit)},
        {ListSweptSphere, "CastSphereAll", sizeof(m3CastHit)},
        {ListSweptCapsule, "CastCapsuleAll", sizeof(m3CastHit)},
        {ListSweptBox, "CastBoxAll", sizeof(m3CastHit)},
        {ListSweptHull, "CastHullAll", sizeof(m3CastHit)},
        {ListMover, "CollideMover", sizeof(m3MoverPlane)},
        {ListMoverFiltered, "CollideMoverFiltered", sizeof(m3MoverPlane)},
        {ListBodyContacts, "Body_GetContactData", sizeof(m3ContactData)},
        {ListShapeContacts, "Shape_GetContactData", sizeof(m3ContactData)},
        {ListWorldContacts, "World_GetContactData", sizeof(m3ContactData)},
        {ListBodies, "World_GetBodies", sizeof(m3BodyId)},
        {ListJoints, "World_GetJoints", sizeof(m3JointId)},
        {ListBodyShapes, "Body_GetShapes", sizeof(m3ShapeId)},
        {ListBodyJoints, "Body_GetJoints", sizeof(m3JointId)},
    };
    // One entry of any call's type: each call stores into the member of
    // its own type, and the union's size and alignment cover them all.
    static union
    {
        m3ContactData contact;
        m3CastHit hit;
        m3MoverPlane plane;
        m3ShapeId shape;
        m3BodyId body;
        m3JointId joint;
    } one[1];
    for (size_t c = 0; c < sizeof(calls) / sizeof(calls[0]); ++c)
    {
        uint64_t misuse = m3World_GetCounters(sc.world).misuseCount;
        int32_t total = calls[c].call(&sc, NULL, 0);
        bool measured = total >= 2 && m3World_GetCounters(sc.world).misuseCount == misuse;
        int32_t shortTotal = calls[c].call(&sc, one, 1);
        bool counted = shortTotal == total && m3World_GetCounters(sc.world).misuseCount == misuse;
        int32_t refusedNull = calls[c].call(&sc, NULL, 3);
        bool nullRefused =
            refusedNull == 0 && m3World_GetCounters(sc.world).misuseCount == misuse + 1u;
        int32_t refusedNegative = calls[c].call(&sc, one, -1);
        bool negativeRefused =
            refusedNegative == 0 && m3World_GetCounters(sc.world).misuseCount == misuse + 2u;
        if (!measured || !counted || !nullRefused || !negativeRefused)
        {
            printf("  %s: total %d, short %d, NULL %d, negative %d\n", calls[c].name, (int)total,
                   (int)shortTotal, (int)refusedNull, (int)refusedNegative);
        }
        CHECK(measured, "a NULL array with capacity 0 measures the total, two or more here");
        CHECK(counted, "a one-entry array returns the same total");
        CHECK(nullRefused && negativeRefused,
              "a NULL array with a positive capacity, or a negative capacity, refuses");
    }
    // A refused call zeroes its array over the whole capacity, so no item
    // an earlier call wrote is read as the answer: a NULL world for every
    // call, and a stale id for the calls that take one.
    ListScene dead = sc;
    dead.world = NULL;
    ListScene stale = sc;
    stale.floorBody.generation += 1;
    stale.floor.generation += 1;
    stale.hub.generation += 1;
    static union
    {
        m3ContactData contact;
        m3CastHit hit;
        m3MoverPlane plane;
        m3ShapeId shape;
        m3BodyId body;
        m3JointId joint;
    } three[3];
    for (size_t c = 0; c < sizeof(calls) / sizeof(calls[0]); ++c)
    {
        const ListScene* refused[2] = {&dead, &stale};
        for (int32_t r = 0; r < 2; ++r)
        {
            memset(three, 0x5A, sizeof(three));
            int32_t got = calls[c].call(refused[r], three, 3);
            if (r == 1 && got != 0)
            {
                continue; // takes no id: the stale scene is an ordinary call
            }
            bool zeroed = true;
            const unsigned char* bytes = (const unsigned char*)three;
            for (size_t k = 0; k < 3 * calls[c].itemBytes; ++k)
            {
                zeroed = zeroed && bytes[k] == 0;
            }
            if (got != 0 || !zeroed)
            {
                printf("  %s with %s: returned %d, array %s\n", calls[c].name,
                       r == 0 ? "a NULL world" : "a stale id", (int)got,
                       zeroed ? "zeroed" : "left as it was");
            }
            CHECK(got == 0 && zeroed, "a refused list call zeroes its whole array");
        }
    }
    // The world comparison refuses a NULL world, a NULL total and a bad
    // array with m3_errorInvalid, a zero total and its rows zeroed over
    // their whole capacity, counting one misuse on the world it was
    // given.
    m3BodyDiff rows[3];
    int32_t total = 7;
    uint64_t misuse = m3World_GetCounters(sc.world).misuseCount;
    memset(rows, 0x5A, sizeof(rows));
    m3Result result = m3World_Compare(NULL, sc.world, rows, 3, &total);
    bool zeroed = true;
    const unsigned char* rowBytes = (const unsigned char*)rows;
    for (size_t k = 0; k < sizeof(rows); ++k)
    {
        zeroed = zeroed && rowBytes[k] == 0;
    }
    CHECK(result == m3_errorInvalid && total == 0 && zeroed &&
              m3World_GetCounters(sc.world).misuseCount == misuse + 1u,
          "a comparison with a NULL world zeroes its rows and counts one misuse");
    total = 7;
    CHECK(m3World_Compare(sc.world, sc.world, NULL, 3, &total) == m3_errorInvalid && total == 0,
          "a NULL array with a positive capacity is refused");
    total = 7;
    CHECK(m3World_Compare(sc.world, sc.world, rows, -1, &total) == m3_errorInvalid && total == 0,
          "a negative capacity is refused");
    CHECK(m3World_Compare(sc.world, sc.world, rows, 3, NULL) == m3_errorInvalid,
          "a NULL total is refused");
    CHECK(m3World_GetCounters(sc.world).misuseCount == misuse + 4u,
          "each refused comparison counts one misuse");

    // Two worlds of different capacities compare slot by slot: every
    // body of the full world is missing from the empty, wider one.
    m3WorldDef other = m3DefaultWorldDef();
    other.bodyCapacity = wd.bodyCapacity + 1;
    m3World* wider = NewWorld(&other);
    total = 0;
    CHECK(m3World_Compare(sc.world, wider, NULL, 0, &total) == m3_success && total == 7,
          "a NULL array with capacity 0 measures");
    memset(rows, 0x5A, sizeof(rows));
    total = 0;
    result = m3World_Compare(sc.world, wider, rows, 3, &total);
    bool missing = true;
    for (int32_t i = 0; i < 3; ++i)
    {
        missing = missing && rows[i].onlyInA && !rows[i].onlyInB &&
                  rows[i].bodyId.index1 == (uint32_t)i + 1u;
    }
    CHECK(result == m3_success && total == 7 && missing,
          "a comparison of different capacities reports every body missing from one side");
    total = 7;
    CHECK(m3World_Compare(sc.world, sc.world, rows, 3, &total) == m3_success && total == 0,
          "a world agrees with itself");
    m3DestroyWorld(wider);
    m3DestroyWorld(sc.world);
}

// An inverted box, lower above upper on any axis, is an argument no
// correct program passes: the query refuses it, counts one misuse and
// zeroes the array over its capacity. A flat or one-point box is a real
// query.
static void TestOverlapAabbRefusesInvertedBox(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3ShapeId shape = NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    m3ShapeId ids[4];
    for (int32_t axis = 0; axis < 3; ++axis)
    {
        m3WorldAabb box = {{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
        double* lower =
            axis == 0 ? &box.lowerBound.x : (axis == 1 ? &box.lowerBound.y : &box.lowerBound.z);
        *lower = 2.0;
        memset(ids, 0xAB, sizeof(ids));
        int32_t n = -1;
        CHECK_REFUSES(world, n = m3World_OverlapAabb(world, box, m3DefaultQueryFilter(), ids, 4),
                      "an inverted box counts one misuse");
        bool zeroed = true;
        for (int32_t k = 0; k < 4; ++k)
        {
            zeroed = zeroed && ids[k].index1 == 0 && ids[k].generation == 0;
        }
        CHECK(n == 0 && zeroed, "and returns 0 with the array zeroed");
    }
    m3WorldAabb flat = {{-1.0, 0.0, -1.0}, {1.0, 0.0, 1.0}};
    int32_t n = -1;
    CHECK_ACCEPTS(world, n = m3World_OverlapAabb(world, flat, m3DefaultQueryFilter(), ids, 4),
                  "a flat box counts no misuse");
    CHECK(n == 1 && ids[0].index1 == shape.index1, "and finds the shape it cuts");
    m3WorldAabb point = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    n = -1;
    CHECK_ACCEPTS(world, n = m3World_OverlapAabb(world, point, m3DefaultQueryFilter(), ids, 4),
                  "a one-point box counts no misuse");
    CHECK(n == 1 && ids[0].index1 == shape.index1, "and finds the shape around the point");
    m3DestroyWorld(world);
}

// Planes live outside the tree, so every overlap offers them apart:
// each one skips a plane the filter hides or whose body is disabled,
// as it skips any other shape.
static int32_t OverlapEach(m3World* world, int32_t kind, m3QueryFilter filter, m3ShapeId* ids)
{
    m3Pos3 center = {0.0, 0.0, 0.0};
    if (kind == 0)
    {
        m3WorldAabb box = {{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
        return m3World_OverlapAabb(world, box, filter, ids, 4);
    }
    if (kind == 1)
    {
        return m3World_OverlapSphere(world, center, 1.0f, filter, ids, 4);
    }
    if (kind == 2)
    {
        return m3World_OverlapCapsule(world, center, (m3Vec3){0.0f, 0.0f, 0.0f},
                                      (m3Vec3){1.0f, 0.0f, 0.0f}, 0.5f, filter, ids, 4);
    }
    if (kind == 3)
    {
        return m3World_OverlapBox(world, center, (m3Vec3){1.0f, 1.0f, 1.0f},
                                  (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}, filter, ids, 4);
    }
    m3Vec3 cloud[2] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}};
    return m3World_OverlapHull(world, center, cloud, 2, 0.5f, filter, ids, 4);
}

static void TestOverlapsSkipHiddenPlanes(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef pd = m3DefaultShapeDef();
    pd.categoryBits = 2;
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3ShapeId plane = NewPlaneShape(world, ground, &pd, &floor);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, 0.25, 0.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
    m3ShapeId shape = NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    m3QueryFilter hide = m3DefaultQueryFilter();
    hide.maskBits = ~2ull;
    m3ShapeId ids[4];
    for (int32_t kind = 0; kind < 5; ++kind)
    {
        CHECK(OverlapEach(world, kind, m3DefaultQueryFilter(), ids) == 2 &&
                  ids[0].index1 == plane.index1 && ids[1].index1 == shape.index1,
              "each overlap finds the plane and the ball");
        CHECK(OverlapEach(world, kind, hide, ids) == 1 && ids[0].index1 == shape.index1,
              "and none finds the plane the filter hides");
    }
    m3Body_Enable(world, ground, false);
    for (int32_t kind = 0; kind < 5; ++kind)
    {
        CHECK(OverlapEach(world, kind, m3DefaultQueryFilter(), ids) == 1 &&
                  ids[0].index1 == shape.index1,
              "nor the plane of a disabled body");
    }
    m3DestroyWorld(world);
}

// A slab of triangles over [0, 6] x [0, 6] m, given in a scattered order:
// the triangle at place p of the row by row grid is the one of place
// (7 p) mod 72.
enum
{
    TILES = 6,
    TRIANGLES = 2 * TILES * TILES
};

static int32_t GivenAs(int32_t place)
{
    return 7 * place % TRIANGLES;
}

static m3ShapeId AddScatteredMesh(m3World* world, m3BodyId body)
{
    m3Vec3 vertices[(TILES + 1) * (TILES + 1)];
    uint16_t indices[3 * TRIANGLES];
    for (int32_t v = 0; v < (TILES + 1) * (TILES + 1); ++v)
    {
        vertices[v] = (m3Vec3){(float)(v % (TILES + 1)), 0.0f, (float)(v / (TILES + 1))};
    }
    for (int32_t place = 0; place < TRIANGLES; ++place)
    {
        int32_t cell = place / 2;
        int32_t v = cell / TILES * (TILES + 1) + cell % TILES;
        int32_t second = place % 2 == 0 ? v + TILES + 2 : v + TILES + 1;
        int32_t third = place % 2 == 0 ? v + 1 : v + TILES + 2;
        uint16_t* at = &indices[3 * GivenAs(place)];
        at[0] = (uint16_t)v;
        at[1] = (uint16_t)second;
        at[2] = (uint16_t)third;
    }
    m3ShapeDef sd = m3DefaultShapeDef();
    return NewMeshShape(world, body, &sd, vertices, (TILES + 1) * (TILES + 1), indices, TRIANGLES);
}

static const m3Vec3 s_down = {0.0f, -2.0f, 0.0f};

// Every cast that gives an m3CastHit, straight down at a point: whether each
// names this element.
static bool AllName(const m3World* world, m3Pos3 at, int32_t element)
{
    m3QueryFilter all = m3DefaultQueryFilter();
    m3Vec3 small = {0.01f, 0.01f, 0.01f};
    m3Vec3 ends[2] = {{0.0f, -0.01f, 0.0f}, {0.0f, 0.01f, 0.0f}};
    m3CastHit hits[7];
    memset(hits, 0x7F, sizeof(hits));
    bool found = m3World_CastRayClosest(world, at, s_down, all, &hits[0]);
    found = m3World_CastRayAll(world, at, s_down, all, &hits[1], 1) == 1 && found;
    found = m3World_CastSphereClosest(world, at, 0.01f, s_down, all, &hits[2]) && found;
    found = m3World_CastCapsuleClosest(world, at, ends[0], ends[1], 0.01f, s_down, all, &hits[3]) &&
            found;
    found = m3World_CastBoxClosest(world, at, small, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}, s_down, all,
                                   &hits[4]) &&
            found;
    found = m3World_CastHullClosest(world, at, ends, 2, s_down, all, &hits[5]) && found;
    found = m3World_CastMover(world, at, 0.01f, 0.01f, s_down, &hits[6]) && found;
    for (int32_t i = 0; i < 7; ++i)
    {
        if (hits[i].element != element)
        {
            (void)printf("cast %d at %.2f, %.2f names %d, not %d\n", i, at.x, at.z, hits[i].element,
                         element);
            found = false;
        }
    }
    return found;
}

// A hit names the triangle of a mesh by its place among the indices the host
// gave, and a height field's cell.
static void TestHitsNameTheElement(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    CHECK(m3Shape_IsValid(world, AddScatteredMesh(world, NewBody(world, &bd))), "the mesh is made");
    static const float heights[(TILES + 1) * (TILES + 3)];
    bd.position.x = 10.0;
    NewHeightFieldShape(world, NewBody(world, &bd), &sd, heights, TILES + 3, TILES + 1, 1.0f);
    bool triangles = true;
    bool cells = true;
    for (int32_t place = 0; place < TRIANGLES; ++place)
    {
        double x = place / 2 % TILES + (place % 2 == 0 ? 0.7 : 0.3);
        double z = place / 2 / TILES + (place % 2 == 0 ? 0.3 : 0.7);
        triangles = AllName(world, (m3Pos3){x, 1.0, z}, GivenAs(place)) && triangles;
        int32_t cell = place / 2 / TILES * (TILES + 2) + place / 2 % TILES;
        cells = AllName(world, (m3Pos3){10.0 + x, 1.0, z}, cell) && cells;
    }
    CHECK(triangles, "every cast names the triangle as it was given");
    CHECK(cells, "and the cell of a height field");

    // Through a corner that six triangles share, and from an overlap with all.
    m3CastHit hit;
    int32_t lowest = TRIANGLES;
    const int32_t around[6] = {0, 1, 3, 2 * TILES, 2 * TILES + 2, 2 * TILES + 3};
    for (int32_t i = 0; i < 6; ++i)
    {
        lowest = GivenAs(around[i]) < lowest ? GivenAs(around[i]) : lowest;
    }
    CHECK(m3World_CastRayClosest(world, (m3Pos3){1.0, 1.0, 1.0}, s_down, m3DefaultQueryFilter(),
                                 &hit) &&
              hit.element == lowest,
          "of the triangles at one corner the lowest answers");
    CHECK(m3World_CastSphereClosest(world, (m3Pos3){3.0, 0.0, 3.0}, 5.0f, s_down,
                                    m3DefaultQueryFilter(), &hit) &&
              hit.fraction == 0.0f && hit.element == 0,
          "and of those a cast starts in");
    m3DestroyWorld(world);
}

// Shapes without triangles or cells to name say so, in every cast.
static void TestOtherShapesNameNone(void)
{
    static const uint8_t cells[4096] = {1};
    for (int32_t kind = 0; kind < 6; ++kind)
    {
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Sphere ball = {{0.5f, 0.0f, 0.5f}, 0.5f};
        m3Capsule capsule = {{0.5f, 0.0f, 0.5f}, {0.5f, 0.2f, 0.5f}, 0.3f};
        m3Cylinder drum = {{0.5f, 0.0f, 0.5f}, {0.5f, 0.4f, 0.5f}, 0.4f};
        m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
        m3ShapeId shape = kind == 0   ? NewSphereShape(world, body, &sd, &ball)
                          : kind == 1 ? NewCapsuleShape(world, body, &sd, &capsule)
                          : kind == 2 ? NewBoxShape(world, body, &sd, (m3Vec3){0.9f, 0.4f, 0.9f})
                          : kind == 3 ? NewCylinderShape(world, body, &sd, &drum, 12)
                          : kind == 4 ? NewPlaneShape(world, body, &sd, &floor)
                                      : NewVoxelChunkShape(world, body, &sd, cells, NULL, 0.9f);
        CHECK(m3Shape_IsValid(world, shape), "the shape is made");
        CHECK(AllName(world, (m3Pos3){0.51, 1.5, 0.52}, -1), "it has no element to name");
        m3DestroyWorld(world);
    }
}

// A number from 0 to 1, the same on every run.
static double NextShare(uint32_t* state)
{
    *state = *state * 1664525u + 1013904223u;
    return (double)(*state >> 8) / 16777216.0;
}

static m3Quat NextTurn(uint32_t* state)
{
    float v[4];
    float length = 0.0f;
    for (int32_t k = 0; k < 4; ++k)
    {
        v[k] = (float)(2.0 * NextShare(state) - 1.0) + 0.001f;
        length += v[k] * v[k];
    }
    length = 1.0f / sqrtf(length);
    return (m3Quat){v[0] * length, v[1] * length, v[2] * length, v[3] * length};
}

// A drum of 32 points, 0.6 m wide and 0.8 m tall, and a box as 8, turned:
// how many points, and in low how far the lowest lies below the base.
static int32_t TurnedPoints(bool drum, m3Quat turn, m3Vec3 points[32], float* low)
{
    int32_t count = drum ? 32 : 8;
    *low = 0.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        float angle = 0.3926991f * (float)(i / 2);
        m3Vec3 p = drum
                       ? (m3Vec3){0.3f * cosf(angle), i % 2 != 0 ? 0.4f : -0.4f, 0.3f * sinf(angle)}
                       : (m3Vec3){(i & 1) != 0 ? 0.3f : -0.3f, (i & 2) != 0 ? 0.2f : -0.2f,
                                  (i & 4) != 0 ? 0.25f : -0.25f};
        points[i] = m3RotateVec3(turn, p);
        *low = points[i].y < *low ? points[i].y : *low;
    }
    return count;
}

// Casts straight down at a floor 200 m wide: every one hits it, where it is.
// The search for the moment of contact could circle there without an end, and
// the cast called that a miss.
static void TestCastsAtAWideFloor(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.rotation = (m3Quat){0.0f, 0.3826834f, 0.0f, 0.9238795f};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){100.0f, 0.5f, 100.0f});
    const m3Vec3 down = {0.0f, -4.0f, 0.0f};
    uint32_t state = 20260708u;
    int32_t missed[3] = {0, 0, 0};
    int32_t wrong = 0;
    for (int32_t i = 0; i < 18000; ++i)
    {
        int32_t kind = i % 3; // a box, a drum, a capsule
        m3Quat turn = NextTurn(&state);
        m3Pos3 at = {80.0 * NextShare(&state) - 40.0, 1.5 + 2.0 * NextShare(&state),
                     80.0 * NextShare(&state) - 40.0};
        m3Vec3 points[32];
        float low;
        m3CastHit hit;
        bool found;
        if (kind == 2)
        {
            m3Vec3 end = m3RotateVec3(turn, (m3Vec3){0.0f, 0.3f, 0.0f});
            low = -fabsf(end.y) - 0.25f;
            found = m3World_CastCapsuleClosest(world, at, end, m3Neg3(end), 0.25f, down,
                                               m3DefaultQueryFilter(), &hit);
        }
        else
        {
            int32_t count = TurnedPoints(kind == 1, turn, points, &low);
            found = m3World_CastHullClosest(world, at, points, count, down, m3DefaultQueryFilter(),
                                            &hit);
        }
        double gap = at.y + (double)low - 0.5 - 4.0 * (double)hit.fraction;
        missed[kind] += found ? 0 : 1;
        wrong += found && (gap > 0.02 || gap < -0.02) ? 1 : 0;
    }
    CHECK(missed[0] == 0, "every box finds the floor");
    CHECK(missed[1] == 0, "every drum does");
    CHECK(missed[2] == 0, "and every capsule");
    CHECK(wrong == 0, "within two centimetres of where it is");
    m3DestroyWorld(world);
}

// How many of 40 box casts from 128 km above a box of a meter, each going aside by a share of
// its height, land after the start on the face that looks up.
static int32_t FarCastsOnTop(const m3World* world, float aside)
{
    int32_t up = 0;
    for (int32_t i = 0; i < 40; ++i)
    {
        double from = 128000.0 + 90.0 * i;
        m3Pos3 start = {0.005 * i - (double)aside * (from - 0.8), from, 0.05};
        m3CastHit hit;
        bool met = m3World_CastBoxClosest(
            world, start, (m3Vec3){0.3f, 0.3f, 0.3f}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f},
            (m3Vec3){aside * 256000.0f, -256000.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        up += met && hit.fraction > 0.0f && hit.normal.y > 0.99f ? 1 : 0;
    }
    return up;
}

// From tens of kilometers away a float's step is as wide as the gap in which a sharp cast
// stops, so the cast can land with none. It still tells which way the face looks, and that is
// not the way the cast came.
static void TestASharpCastFromFarAwayHasANormal(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(FarCastsOnTop(world, 0.0f) == 40, "a box cast down from 128 km lands on the top");
    CHECK(FarCastsOnTop(world, 0.25f) == 40, "one at an angle has the top's normal, not its way");
    CHECK(FarCastsOnTop(world, 1.0f) == 40, "nor one at 45 degrees");
    m3DestroyWorld(world);
}

static uint32_t s_tileSeed = 7u;

static float TileRandom(float most)
{
    s_tileSeed = s_tileSeed * 1664525u + 1013904223u;
    return most * ((float)(s_tileSeed >> 8) / 8388608.0f - 1.0f);
}

// Nine boxes side by side on a tilted or a turned floor, each long and thin and turned by a
// quarter or a half of its own, so that each rounds a ray in another way.
static m3World* NewPlanks(m3Quat turn, float length)
{
    static const m3Quat own[3] = {
        {0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f, 1.0f}};
    const m3Vec3 halves[3] = {
        {0.5f, 0.5f, 0.5f * length}, {0.5f * length, 0.5f, 0.5f}, {0.5f, 0.5f * length, 0.5f}};
    m3WorldDef worldDef = m3DefaultWorldDef();
    m3World* world = NewWorld(&worldDef);
    for (int32_t i = 0; i < 9; ++i)
    {
        int32_t row = i / 3;
        m3Vec3 at = {(float)(i % 3 - 1), -0.5f, length * (float)(row - 1)};
        at = m3RotateVec3(turn, at);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){(double)at.x, (double)at.y, (double)at.z};
        bd.rotation = m3NormalizeQuat(m3MulQuat(turn, m3NormalizeQuat(own[i % 3])));
        m3ShapeDef def = m3DefaultShapeDef();
        NewBoxShape(world, NewBody(world, &bd), &def, halves[i % 3]);
    }
    return world;
}

// A ray in the plane where two boxes meet hits the floor they make. Each box rounds the ray
// into its own frame, and both saw it pass outside: one such ray in ten fell through.
static void TestNoRayFallsBetweenTwoBoxes(void)
{
    m3QueryFilter all = m3DefaultQueryFilter();
    int32_t fell = 0;
    int32_t unlike = 0;
    int32_t stopped = 0;
    for (int32_t level = 0; level < 60; ++level)
    {
        m3Quat turn = {0.0f, level % 2 == 0 ? 1.0f : TileRandom(1.0f), 0.0f, 1.0f};
        turn.x = level % 3 == 0 ? TileRandom(0.3f) : 0.0f;
        turn = m3NormalizeQuat(turn);
        float length = level % 5 < 2 ? 1.0f : 100.0f;
        m3World* world = NewPlanks(turn, length);
        for (int32_t i = 0; i < 40; ++i)
        {
            float x = i % 4 < 2 ? 0.5f : -0.5f;
            float z = i % 8 == 0 ? 0.5f * length : TileRandom(1.4f * length);
            m3Vec3 at = m3RotateVec3(turn, (m3Vec3){x, 0.0f, z});
            m3Vec3 up = m3RotateVec3(turn, (m3Vec3){0.0f, 3.0f, TileRandom(2.0f * length)});
            m3Pos3 from = {(double)at.x + (double)up.x, (double)at.y + (double)up.y,
                           (double)at.z + (double)up.z};
            m3CastHit hit;
            bool met = m3World_CastRayClosest(world, from, m3MulSV3(-2.0f, up), all, &hit);
            fell += !met || hit.fraction > 0.501f ? 1 : 0;
            m3CastHit first;
            int32_t count = m3World_CastRayAll(world, from, m3MulSV3(-2.0f, up), all, &first, 1);
            unlike += count < 1 || first.fraction != hit.fraction ? 1 : 0;
            // And back from there, a hair above: the point itself may lie below the top.
            m3Vec3 lift = m3RotateVec3(turn, (m3Vec3){0.0f, 1.0e-6f, 0.0f});
            m3Pos3 above = {hit.point.x + (double)lift.x, hit.point.y + (double)lift.y,
                            hit.point.z + (double)lift.z};
            m3CastHit back;
            stopped +=
                length < 2.0f && m3World_CastRayClosest(world, above, up, all, &back) ? 1 : 0;
        }
        m3DestroyWorld(world);
    }
    // The same picture turned by a quarter: a ray a hair above the floor passes the side of
    // the next box as closely, and nothing closes its other side. Every second one runs along
    // a seam, where it is a hair beside two boxes as well.
    for (int32_t level = 0; level < 20; ++level)
    {
        m3Quat turn = {0.0f, level < 10 ? 0.0f : TileRandom(1.0f), 0.0f, 1.0f};
        turn = m3NormalizeQuat(turn);
        m3World* world = NewPlanks(turn, 1.0f);
        for (int32_t i = 0; i < 40; ++i)
        {
            bool along = i % 2 != 0;
            m3Vec3 from = {along ? 0.5f : TileRandom(1.4f), 0.0f, TileRandom(1.4f)};
            m3Vec3 way = {along ? 0.0f : TileRandom(5.0f), 0.0f, TileRandom(5.0f)};
            from = m3RotateVec3(turn, from);
            double above = 4.0e-7 * (1 + i % 5);
            m3CastHit hit;
            stopped +=
                m3World_CastRayClosest(world, (m3Pos3){(double)from.x, above, (double)from.z},
                                       m3RotateVec3(turn, way), all, &hit)
                    ? 1
                    : 0;
        }
        m3DestroyWorld(world);
    }
    CHECK(fell == 0, "no ray falls between two boxes");
    CHECK(unlike == 0, "and the list of its hits begins with the nearest one");
    CHECK(stopped == 0, "a ray back from there, or a hair above the floor, is free");
}

// Down a wall, from where another ray met it, to the boxes at its foot.
static void TestARayDownAWallMeetsTheFloor(void)
{
    m3QueryFilter all = m3DefaultQueryFilter();
    int32_t fell = 0;
    for (int32_t level = 0; level < 30; ++level)
    {
        m3Quat turn = m3NormalizeQuat((m3Quat){0.0f, TileRandom(1.0f), 0.0f, 1.0f});
        m3World* world = NewPlanks(turn, 1.0f);
        m3Vec3 middle = m3RotateVec3(turn, (m3Vec3){0.75f, 1.0f, 0.0f});
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){(double)middle.x, (double)middle.y, (double)middle.z};
        bd.rotation = turn;
        m3ShapeDef def = m3DefaultShapeDef();
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){0.25f, 1.0f, 1.5f});
        for (int32_t i = 0; i < 40; ++i)
        {
            m3Vec3 from = {0.0f, 1.0f + TileRandom(0.9f), TileRandom(1.4f)};
            m3Vec3 o = m3RotateVec3(turn, from);
            m3CastHit wall;
            bool met =
                m3World_CastRayClosest(world, (m3Pos3){(double)o.x, (double)o.y, (double)o.z},
                                       m3RotateVec3(turn, (m3Vec3){2.0f, 0.0f, 0.0f}), all, &wall);
            m3CastHit foot;
            met = met && m3World_CastRayClosest(world, wall.point, (m3Vec3){0.0f, -2.0f, 0.0f}, all,
                                                &foot);
            fell += !met || fabs(foot.point.y) > 1.0e-5 ? 1 : 0;
        }
        m3DestroyWorld(world);
    }
    CHECK(fell == 0, "no ray falls between a wall and the floor");
}

// Two rows of two boxes, with less than rounding between the left ones and the right ones. A
// ray down between two boxes is stopped, but not between a box and a sensor. One that runs along
// the gap, a hair above all, is outside of each box by its side and by its top, and free.
static void TestWhatClosesASeam(void)
{
    for (int32_t sensor = 0; sensor < 2; ++sensor)
    {
        m3WorldDef worldDef = m3DefaultWorldDef();
        m3World* world = NewWorld(&worldDef);
        for (int32_t i = 0; i < 4; ++i)
        {
            bool right = i % 2 != 0;
            m3ShapeDef def = m3DefaultShapeDef();
            def.isSensor = sensor != 0 && !right;
            m3BodyDef bd = m3DefaultBodyDef();
            bd.position = (m3Pos3){right ? 1.0 + 4.0e-7 : -1.0, 0.0, i < 2 ? 0.0 : 2.0};
            NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){1.0f, 1.0f, 1.0f});
        }
        m3QueryFilter all = m3DefaultQueryFilter();
        m3CastHit hit;
        bool met = m3World_CastRayClosest(world, (m3Pos3){2.0e-7, 3.0, 0.1},
                                          (m3Vec3){0.0f, -6.0f, 0.0f}, all, &hit);
        CHECK(met == (sensor == 0), "two boxes close a seam, a box and a sensor do not");
        met = m3World_CastRayClosest(world, (m3Pos3){2.0e-7, 1.0 + 2.0e-7, -0.5},
                                     (m3Vec3){0.0f, 0.0f, 6.0f}, all, &hit);
        CHECK(!met, "a ray along a seam, a hair above it, is free");
        // This one sinks so slowly that it is above the boxes until they end.
        met = m3World_CastRayClosest(world, (m3Pos3){2.0e-7, 1.0 + 4.0e-6, -0.5},
                                     (m3Vec3){0.0f, -6.0e-6f, 6.0f}, all, &hit);
        CHECK(!met || hit.point.z <= 3.0 + 1.0e-5, "nothing stops a ray where the floor has ended");
        m3DestroyWorld(world);
    }
}

// A cube between slabs of 100 m rounds a ray less than they do. One that the slab has lost by
// its own rounding may lie further from the cube than the cube's.
static void TestASlabAndACubeMakeNoGap(void)
{
    int32_t lost = 0;
    for (int32_t turn = 0; turn < 40; ++turn)
    {
        m3WorldDef worldDef = m3DefaultWorldDef();
        m3World* world = NewWorld(&worldDef);
        m3ShapeDef def = m3DefaultShapeDef();
        m3BodyDef bd = m3DefaultBodyDef();
        bd.rotation = m3NormalizeQuat((m3Quat){0.0f, 0.06f * (float)turn, 0.0f, 1.0f});
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){0.5f, 0.5f, 0.5f});
        double y = (double)bd.rotation.y;
        double w = (double)bd.rotation.w;
        bd.position = (m3Pos3){50.5 * (w * w - y * y), 0.0, -50.5 * 2.0 * w * y};
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){50.0f, 0.5f, 50.0f});
        for (int32_t i = 0; i < 50; ++i)
        {
            m3Vec3 at = {0.5f, 2.0f, -0.49f + 0.0196f * (float)i};
            at = m3RotateVec3(bd.rotation, at);
            m3CastHit hit;
            m3Pos3 from = {(double)at.x, (double)at.y, (double)at.z};
            bool met = m3World_CastRayClosest(world, from, (m3Vec3){0.0f, -4.0f, 0.0f},
                                              m3DefaultQueryFilter(), &hit);
            lost += met ? 0 : 1;
        }
        m3DestroyWorld(world);
    }
    CHECK(lost == 0, "no ray falls between a cube and a slab");
}

int main(void)
{
    TestASharpCastFromFarAwayHasANormal();
    TestOverlapBeyondTwoHundredFiftySix();
    TestOverlapsSkipHiddenPlanes();
    TestLongPathsMeetFarPieces();
    TestContactEvents();
    TestRayHitsEveryFamily();
    TestRayClosestOfMany();
    TestListOutputs();
    TestCastHitContract();
    TestShapeCasts();
    TestCastTieGoesToLowerIndex();
    TestRayStartInsideContract();
    TestMultiHitSorted();
    TestPointAndOverlaps();
    TestCastsAgainstMeshAndPlane();
    TestCastsFromFarAwayMeetThePlane();
    TestOverlapAndInsideFamilies();
    TestFarPointsMissVoxels();
    TestPointTakesFilter();
    TestPointSkipsDisabledBodies();
    TestGenericCasts();
    TestQueriesFindMovedBodies();
    TestMovedBoxesRollBack();
    TestSensorPassThrough();
    TestSensorEventRoles();
    TestSensorSleepAndBullets();
    TestFarRaysKeepTheirNormal();
    TestDiagonalFarRaysKeepTheirNormal();
    TestOverlapAabbRefusesInvertedBox();
    TestHitsNameTheElement();
    TestOtherShapesNameNone();
    TestCastsAtAWideFloor();
    TestNoRayFallsBetweenTwoBoxes();
    TestARayDownAWallMeetsTheFloor();
    TestWhatClosesASeam();
    TestASlabAndACubeMakeNoGap();
    if (s_failures == 0)
    {
        printf("test_queries: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
