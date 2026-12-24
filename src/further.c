// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "further.h"

#include "allocator.h"
#include "manifold.h"

#include <string.h>

int64_t m3FurtherBytes(const m3World* world)
{
    return (int64_t)world->contacts.furtherCapacity *
           (int64_t)(sizeof(uint64_t) + sizeof(m3Manifold));
}

M3_NODISCARD static bool AnyAlive(const uint8_t* alive, int32_t capacity)
{
    bool any = false;
    for (int32_t i = 0; i < capacity && !any; ++i)
    {
        any = alive[i] != 0;
    }
    return any;
}

bool m3FurtherInUse(const m3World* world, const uint8_t* meshAlive, const uint8_t* fieldAlive,
                    const uint8_t* voxelAlive)
{
    return AnyAlive(meshAlive, world->meshes.meshCapacity) ||
           AnyAlive(fieldAlive, world->shapes.shapeCapacity) ||
           AnyAlive(voxelAlive, world->voxels.voxelCapacity);
}

bool m3FurtherReserve(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->furtherKeys != NULL)
    {
        return true;
    }
    int64_t room = contacts->furtherCapacity;
    uint64_t* keys = (uint64_t*)m3AllocArray(&world->heap, room, (int64_t)sizeof(uint64_t));
    m3Manifold* manifolds =
        (m3Manifold*)m3AllocArray(&world->heap, room, (int64_t)sizeof(m3Manifold));
    if (keys == NULL || manifolds == NULL)
    {
        m3Free(&world->heap, keys);
        m3Free(&world->heap, manifolds);
        return false;
    }
    contacts->furtherKeys = keys;
    contacts->furtherManifolds = manifolds;
    return true;
}

void m3FurtherFree(m3World* world)
{
    m3Free(&world->heap, world->contacts.furtherKeys);
    m3Free(&world->heap, world->contacts.furtherManifolds);
    world->contacts.furtherKeys = NULL;
    world->contacts.furtherManifolds = NULL;
    world->contacts.furtherCount = 0;
}

void m3FurtherClear(m3World* world, int32_t from, int32_t to)
{
    for (int32_t i = from; i < to; ++i)
    {
        world->contacts.furtherKeys[i] = 0;
        memset(&world->contacts.furtherManifolds[i], 0, sizeof(m3Manifold));
    }
}

void m3FurtherForget(m3World* world, int32_t shape)
{
    m3Contacts* contacts = &world->contacts;
    int32_t kept = 0;
    for (int32_t i = 0; i < contacts->furtherCount; ++i)
    {
        uint64_t key = contacts->furtherKeys[i];
        if ((int32_t)(key >> 32) != shape && (int32_t)(key & 0xFFFFFFFFu) != shape)
        {
            contacts->furtherKeys[kept] = key;
            contacts->furtherManifolds[kept] = contacts->furtherManifolds[i];
            kept += 1;
        }
    }
    m3FurtherClear(world, kept, contacts->furtherCount);
    contacts->furtherCount = kept;
}

int32_t m3FirstFurther(const m3Contacts* contacts, uint64_t key)
{
    int32_t from = 0;
    for (int32_t to = contacts->furtherCount; from < to;)
    {
        int32_t middle = from + (to - from) / 2;
        bool below = contacts->furtherKeys[middle] < key;
        from = below ? middle + 1 : from;
        to = below ? to : middle;
    }
    return from;
}

float m3FurtherReach(const m3World* world, int32_t shapeA, int32_t shapeB, float dt)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    float speed = m3Length3(m3Sub3(bodies->linearVelocities[b], bodies->linearVelocities[a])) +
                  m3Length3(bodies->angularVelocities[a]) * bodies->maxExtents[a] +
                  m3Length3(bodies->angularVelocities[b]) * bodies->maxExtents[b];
    return m3MinF(M3_FURTHER_REACH + dt * speed, M3_SPECULATIVE_DISTANCE);
}

static m3Manifold ManifoldAt(const uint8_t* manifolds, int32_t index)
{
    m3Manifold m;
    memcpy(&m, manifolds + (size_t)index * sizeof(m), sizeof(m));
    return m;
}

static uint64_t KeyAt(const uint8_t* keys, int32_t index)
{
    uint64_t key;
    memcpy(&key, keys + (size_t)index * sizeof(key), sizeof(key));
    return key;
}

// A touching manifold of finite numbers along a unit normal.
M3_NODISCARD static bool TouchingValid(const m3Manifold* m)
{
    float length2 = m3Dot3(m->normal, m->normal);
    bool ok = m->pointCount > 0 && m->pointCount <= M3_MANIFOLD_MAX_POINTS &&
              m3FiniteV3(m->normal) && length2 > 0.99f && length2 < 1.01f &&
              m3FiniteV3(m->frictionImpulse) && m3FiniteF(m->twistImpulse) &&
              m3FiniteV3(m->rollingImpulse);
    for (int32_t k = 0; ok && k < M3_MANIFOLD_MAX_POINTS; ++k)
    {
        const m3ManifoldPoint* p = &m->points[k];
        ok = m3FiniteV3(p->anchorA) && m3FiniteV3(p->anchorB) && m3FiniteF(p->separation) &&
             m3FiniteF(p->normalImpulse);
    }
    return ok;
}

M3_NODISCARD static bool AllZero(const uint8_t* bytes, size_t count)
{
    bool zero = true;
    for (size_t i = 0; i < count && zero; ++i)
    {
        zero = bytes[i] == 0;
    }
    return zero;
}

// The entries by themselves.
M3_NODISCARD static bool EntriesValid(const m3FurtherTable* table)
{
    int32_t run = 0; // entries of this pair before this one
    for (int32_t i = 0; i < table->count; ++i)
    {
        m3Manifold m = ManifoldAt(table->manifolds, i);
        uint64_t key = KeyAt(table->keys, i);
        uint64_t before = i > 0 ? KeyAt(table->keys, i - 1) : 0;
        run = i > 0 && key == before ? run + 1 : 0;
        if ((i > 0 && key < before) || run >= M3_MAX_FURTHER || !TouchingValid(&m))
        {
            return false;
        }
        for (int32_t k = 1; k <= run; ++k)
        {
            m3Manifold other = ManifoldAt(table->manifolds, i - k);
            if (m3Dot3(m.normal, other.normal) >= M3_ONE_WAY_IN_WORLD)
            {
                return false;
            }
        }
    }
    return true;
}

bool m3FurtherRestZero(const m3World* world, const m3FurtherTable* table)
{
    size_t count = (size_t)table->count;
    size_t rest = (size_t)world->contacts.furtherCapacity - count;
    return AllZero(table->keys + count * sizeof(uint64_t), rest * sizeof(uint64_t)) &&
           AllZero(table->manifolds + count * sizeof(m3Manifold), rest * sizeof(m3Manifold));
}

bool m3FurtherValid(const m3World* world, const m3FurtherTable* table)
{
    if (table->count < 0 || table->count > m3FurtherRoom(&world->contacts, table->pairCount) ||
        !EntriesValid(table))
    {
        return false;
    }
    int32_t pair = 0;
    for (int32_t i = 0; i < table->count; ++i)
    {
        uint64_t key = KeyAt(table->keys, i);
        // Both lists ascend, so one walk finds every pair.
        while (pair < table->pairCount && KeyAt(table->pairKeys, pair) < key)
        {
            pair += 1;
        }
        if (pair == table->pairCount || KeyAt(table->pairKeys, pair) != key)
        {
            return false;
        }
        size_t a = (size_t)(key >> 32); // below the capacity, as the pair's key is
        size_t b = (size_t)(key & 0xFFFFFFFFu);
        m3Manifold first = ManifoldAt(table->firsts, pair);
        m3Manifold m = ManifoldAt(table->manifolds, i);
        if (first.pointCount <= 0 || m3Dot3(first.normal, m.normal) >= M3_ONE_WAY_IN_WORLD ||
            m3ManyPieces(table->types[a]) == m3ManyPieces(table->types[b]) ||
            (table->sensors[a] | table->sensors[b]) != 0)
        {
            return false;
        }
    }
    return true;
}

bool m3FurtherIntact(const m3World* world)
{
    const m3Contacts* contacts = &world->contacts;
    m3FurtherTable table = {(const uint8_t*)contacts->furtherKeys,
                            (const uint8_t*)contacts->furtherManifolds,
                            contacts->furtherCount,
                            contacts->pairCount,
                            (const uint8_t*)contacts->pairKeys,
                            (const uint8_t*)contacts->manifolds,
                            world->shapes.shapeType,
                            world->shapes.shapeSensor};
    return table.keys == NULL ? table.count == 0 : m3FurtherValid(world, &table);
}
