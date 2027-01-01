// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's hash leaves out the shape of the broadphase tree, so two worlds of one hash may
// have different trees: one was restored, or had its bodies taken away and put back. They have
// to step on to the same bits and answer alike. Asked in rooms so dense that whatever is read
// in the order of the leaves, or cut short by it, comes out otherwise: bodies of all kinds on
// a mesh or on tiles, bullets, sensors, joints, and pair tables that are full.
// test_tree_shape asks the same of a yard, and of ties.

#include "dynamic_tree.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include "maul3d/joint.h"

#include <stdio.h>
#include <string.h>

enum
{
    ROOMS = 6,
    BODIES = 200,
    STEPS = 30,
    CELLS = 8
};

typedef struct Room
{
    m3World* world;
    m3BodyId bodies[BODIES];
} Room;

static uint32_t s_state;

static float Between(float from, float to)
{
    s_state = s_state * 1664525u + 1013904223u;
    return from + (to - from) * ((float)(s_state >> 8) / 16777216.0f);
}

static m3Vec3 Within(float most)
{
    m3Vec3 v;
    v.x = Between(-most, most);
    v.y = Between(-most, most);
    v.z = Between(-most, most);
    return v;
}

static void LayMesh(m3World* world, m3BodyId ground)
{
    m3Vec3 points[(CELLS + 1) * (CELLS + 1)];
    uint16_t triangles[6 * CELLS * CELLS];
    int32_t n = 0;
    for (int32_t i = 0; i < (CELLS + 1) * (CELLS + 1); ++i)
    {
        int32_t row = i / (CELLS + 1);
        points[i] = (m3Vec3){0.5f * (float)(i % (CELLS + 1)) - 2.0f, Between(0.0f, 0.1f),
                             0.5f * (float)row - 2.0f};
    }
    for (int32_t i = 0; i < CELLS * CELLS; ++i)
    {
        int32_t a = i / CELLS * (CELLS + 1) + i % CELLS;
        const int32_t corners[6] = {a, a + CELLS + 1, a + 1, a + 1, a + CELLS + 1, a + CELLS + 2};
        for (int32_t k = 0; k < 6; ++k)
        {
            triangles[n++] = (uint16_t)corners[k];
        }
    }
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId id;
    CHECK(m3CreateMeshShape(world, ground, &def, points, (CELLS + 1) * (CELLS + 1), triangles,
                            n / 3, &id) == m3_success,
          "the floor is made");
}

static void LayGround(m3World* world, bool ofMesh)
{
    m3ShapeDef def = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    for (int32_t side = -1; side <= 1; side += 2)
    {
        bd.position = (m3Pos3){2.0 * side, 2.0, 0.0};
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){0.2f, 3.0f, 2.0f});
        bd.position = (m3Pos3){0.0, 2.0, 2.0 * side};
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){2.0f, 3.0f, 0.2f});
    }
    if (ofMesh)
    {
        LayMesh(world, ground);
        return;
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        int32_t row = i / 2;
        bd.position = (m3Pos3){2.0 * (i % 2) - 1.0, -0.5, 2.0 * row - 1.0};
        NewBoxShape(world, NewBody(world, &bd), &def, (m3Vec3){1.0f, 0.5f, 1.0f});
    }
}

static void GiveShape(m3World* world, m3BodyId body, int32_t kind)
{
    m3ShapeDef def = m3DefaultShapeDef();
    def.isSensor = Between(0.0f, 1.0f) < 0.06f;
    float size = Between(0.06f, 0.25f);
    if (kind == 0)
    {
        const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, size};
        NewSphereShape(world, body, &def, &ball);
    }
    else if (kind == 1)
    {
        const m3Capsule rod = {{0.0f, -size, 0.0f}, {0.0f, size, 0.0f}, 0.5f * size};
        NewCapsuleShape(world, body, &def, &rod);
    }
    else
    {
        NewBoxShape(world, body, &def, (m3Vec3){size, 0.3f * size, 0.7f * size});
    }
}

static Room Fill(int32_t scene)
{
    static const int32_t pairs[3] = {0, BODIES, 3 * BODIES};
    s_state = (uint32_t)scene + 1u;
    Room room;
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 16;
    def.shapeCapacity = BODIES + 16;
    def.pairCapacity = pairs[scene % 3];
    room.world = NewWorld(&def);
    LayGround(room.world, scene % 2 != 0);
    for (int32_t i = 0; i < BODIES; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = i % 20 == 0 ? m3_kinematicBody : m3_dynamicBody;
        m3Vec3 at = Within(1.6f);
        bd.position = (m3Pos3){(double)at.x, (double)at.y + 1.8, (double)at.z};
        m3Vec3 axis = Within(1.0f);
        bd.rotation = m3NormalizeQuat((m3Quat){axis.x, axis.y, axis.z, 0.7f});
        bool fast = i % 7 == 1;
        bd.linearVelocity = Within(fast ? 80.0f : (i % 20 == 0 ? 1.0f : 3.0f));
        bd.angularVelocity = Within(5.0f);
        room.bodies[i] = NewBody(room.world, &bd);
        m3Body_EnableBullet(room.world, room.bodies[i], fast && i % 2 == 0);
        GiveShape(room.world, room.bodies[i], i % 3);
        if (i % 10 == 5)
        {
            m3SphericalJointDef joint = m3DefaultSphericalJointDef();
            joint.bodyIdA = room.bodies[i - 1];
            joint.bodyIdB = room.bodies[i];
            m3JointId id;
            CHECK(m3CreateSphericalJoint(room.world, &joint, &id) == m3_success, "a joint");
        }
    }
    return room;
}

static bool s_untouched = true; // what lies behind the planes that count

static uint64_t Add(uint64_t hash, const void* data, size_t size)
{
    return m3Hash64(hash, data, (int64_t)size);
}

// What a world answers to some queries, each with room for all and cut short. The arrays are
// hashed whole, with what lies behind the count.
static uint64_t Answers(const m3World* world, int32_t step, int32_t room)
{
    m3CastHit hits[32];
    m3ShapeId ids[64];
    m3MoverPlane planes[M3_MAX_MOVER_PLANES];
    m3QueryFilter all = m3DefaultQueryFilter();
    uint64_t hash = M3_HASH_INIT;
    s_state = (uint32_t)step + 99u;
    for (int32_t i = 0; i < 30; ++i)
    {
        m3Vec3 o = Within(1.6f);
        m3Pos3 from = {(double)o.x, (double)o.y + 1.5, (double)o.z};
        m3Vec3 way = Within(4.0f);
        memset(hits, 0xA5, sizeof(hits));
        memset(ids, 0xA5, sizeof(ids));
        memset(planes, 0xA5, sizeof(planes));
        int32_t count = m3World_CastRayAll(world, from, way, all, hits, 2 * room);
        hash = Add(Add(hash, &count, sizeof(count)), hits, sizeof(hits));
        bool hit = m3World_CastSphereClosest(world, from, 0.1f, way, all, &hits[0]);
        hash = Add(Add(hash, &hit, sizeof(hit)), &hits[0], sizeof(hits[0]));
        count = m3World_OverlapSphere(world, from, 0.6f, all, ids, 4 * room);
        hash = Add(Add(hash, &count, sizeof(count)), ids, sizeof(ids));
        count = m3World_CollideMover(world, from, 0.4f, 0.3f, 0.05f, planes, room);
        hash = Add(Add(hash, &count, sizeof(count)), planes, sizeof(planes));
        const uint8_t* bytes = (const uint8_t*)planes;
        for (size_t k = (size_t)(count < room ? count : room) * sizeof(planes[0]);
             k < sizeof(planes); ++k)
        {
            s_untouched = s_untouched && bytes[k] == 0xA5u;
        }
    }
    return hash;
}

M3_NODISCARD static bool NextLeaf(int32_t shape, void* userContext)
{
    uint64_t* order = (uint64_t*)userContext;
    *order = Add(*order, &shape, sizeof(shape));
    return true;
}

static uint64_t OrderOfLeaves(const m3World* world)
{
    const double low[3] = {-1000.0, -1000.0, -1000.0};
    const double high[3] = {1000.0, 1000.0, 1000.0};
    uint64_t order = M3_HASH_INIT;
    m3TreeQuery(&world->broadphase.tree, low, high, NextLeaf, &order);
    return order;
}

int main(void)
{
    for (int32_t scene = 0; scene < ROOMS; ++scene)
    {
        Room kept = Fill(scene);
        Room other = Fill(scene);
        bool same = true;
        bool alike = true;
        bool shaped = false; // otherwise, in some step
        for (int32_t step = 0; step < STEPS; ++step)
        {
            CHECK(m3World_RebuildBroadphase(other.world) == m3_success, "the tree is built anew");
            shaped = shaped || OrderOfLeaves(kept.world) != OrderOfLeaves(other.world);
            if (step % 5 == 0)
            {
                alike = alike && Answers(kept.world, step, 2) == Answers(other.world, step, 2) &&
                        Answers(kept.world, step, 16) == Answers(other.world, step, 16);
            }
            CHECK(m3World_Step(kept.world, 1.0f / 60.0f, 4) == m3_success, "one steps");
            CHECK(m3World_Step(other.world, 1.0f / 60.0f, 4) == m3_success, "the other steps");
            same = same && m3World_Hash(kept.world) == m3World_Hash(other.world);
        }
        CHECK(shaped, "their trees differ");
        CHECK(same, "worlds of one hash and two trees step to the same bits");
        CHECK(alike, "and answer every query alike");
        m3DestroyWorld(kept.world);
        m3DestroyWorld(other.world);
    }
    CHECK(s_untouched, "a list call leaves the array behind its entries as it was");
    if (s_failures == 0)
    {
        printf("test_tree_twins: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
