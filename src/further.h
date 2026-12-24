// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Further manifolds. A pair keeps its first manifold in the pair table. One
// with ground in many pieces, a mesh, a height field or a voxel chunk, can
// touch it in other directions too, and those are here, in the order of
// their pairs. A world takes the table with its first such shape, so one
// without them pays nothing for it.

#ifndef MAUL3D_SRC_FURTHER_H
#define MAUL3D_SRC_FURTHER_H

#include "world_internal.h"

enum
{
    M3_MAX_FURTHER = 3 // of one pair
};

// Two directions are apart when their normals' dot product is below this,
// some 8 degrees: nearer ones are one manifold.
#define M3_ONE_WAY 0.99f

// The bound restore holds them to. A step tells most of them apart in the
// ground's frame, and turning them into the world's rounds.
#define M3_ONE_WAY_IN_WORLD 0.9901f

// A further manifold is made where its deepest point is no more apart than
// this and the way of the two bodies in the step. The first one may be apart
// by the whole of a contact's reach.
#define M3_FURTHER_REACH 0.005f

// That distance for a pair. It hangs on nothing that can change while both
// bodies sleep: they have no speed, and what gravity adds in a step is in the
// constant.
float m3FurtherReach(const m3World* world, int32_t shapeA, int32_t shapeB, float dt);

// Set in the flags of a pair's first point when the table had no room for
// one of its further manifolds. Such a pair is rebuilt in every step, asleep
// too: with room it would have more, so what it keeps is not what a rebuild
// gives, and a restored world would part from this one.
#define M3_WAYS_LEFT_OUT 2u

// The step's contacts by index: first the pairs' own manifolds, then the
// further ones.
static inline m3Manifold* m3ContactManifold(const m3World* world, int32_t contact)
{
    int32_t pairs = world->contacts.pairCount;
    return contact < pairs ? &world->contacts.manifolds[contact]
                           : &world->contacts.furtherManifolds[contact - pairs];
}

static inline uint64_t m3ContactKey(const m3World* world, int32_t contact)
{
    int32_t pairs = world->contacts.pairCount;
    return contact < pairs ? world->contacts.pairKeys[contact]
                           : world->contacts.furtherKeys[contact - pairs];
}

// Whether a shape type is ground in many pieces.
M3_NODISCARD static inline bool m3ManyPieces(uint8_t type)
{
    return type == (uint8_t)m3_meshShape || type == (uint8_t)m3_heightFieldShape ||
           type == (uint8_t)m3_voxelChunkShape;
}

// How many further manifolds a step can hold beside its pairs. The two share
// the room the step's scratch has for contacts, which is the pairs' capacity.
static inline int32_t m3FurtherRoom(const m3Contacts* contacts, int32_t pairCount)
{
    int32_t left = contacts->pairCapacity - pairCount;
    return left < contacts->furtherCapacity ? left : contacts->furtherCapacity;
}

// The first further manifold of a pair, or where it would be.
int32_t m3FirstFurther(const m3Contacts* contacts, uint64_t key);

// Bytes of a whole table of this world.
int64_t m3FurtherBytes(const m3World* world);

// Whether a world has ground in many pieces, by the live flags of its mesh,
// height field and voxel slots. A snapshot holds the table exactly then, so
// its size changes with the shapes and never from step to step.
M3_NODISCARD bool m3FurtherInUse(const m3World* world, const uint8_t* meshAlive,
                                 const uint8_t* fieldAlive, const uint8_t* voxelAlive);

// Takes the table where the world has none. False only when the allocator
// refuses, with the world as it was.
M3_NODISCARD bool m3FurtherReserve(m3World* world);
void m3FurtherFree(m3World* world);

// Zeroes the entries from one to before another: a snapshot holds the whole
// table, so what is behind the last one is zero.
void m3FurtherClear(m3World* world, int32_t from, int32_t to);

// Drops what a shape's pairs hold, when it goes.
void m3FurtherForget(m3World* world, int32_t shape);

// A table of further manifolds and what its world says of their pairs, as
// bytes, since those of a snapshot need not be aligned.
typedef struct m3FurtherTable
{
    const uint8_t* keys;
    const uint8_t* manifolds;
    int32_t count;
    int32_t pairCount;
    const uint8_t* pairKeys;
    const uint8_t* firsts; // the pairs' own manifolds
    const uint8_t* types;
    const uint8_t* sensors;
} m3FurtherTable;

// Whether a table is one a step can have left in a world of these
// capacities: entries in the order of their pairs, at most M3_MAX_FURTHER of
// one, each a finite touching manifold of a pair that touches ground in many
// pieces, solid on both sides, and pushes another way than the pair's
// others. The pairs' keys are in range and ascend.
M3_NODISCARD bool m3FurtherValid(const m3World* world, const m3FurtherTable* table);

// Whether nothing is behind the entries of a table that is valid. It reads
// the whole room, so a step does not ask it of its own table.
M3_NODISCARD bool m3FurtherRestZero(const m3World* world, const m3FurtherTable* table);

// Whether the world's own table is valid, at a cost by its entries: a step
// asserts it, so it leaves what a restore takes.
M3_NODISCARD bool m3FurtherIntact(const m3World* world);

#endif // MAUL3D_SRC_FURTHER_H
