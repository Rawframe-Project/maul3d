// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The table of a world's state: every array the world owns or snapshots,
// with its element size, how many it holds and what a restore checks in it.
// Its order is the snapshot's.

#ifndef MAUL3D_SRC_STATE_TABLE_H
#define MAUL3D_SRC_STATE_TABLE_H

#include "world_internal.h"

// The world's id pools, in the order a snapshot's header counts them.
typedef enum m3StatePool
{
    m3_pool_body,
    m3_pool_shape,
    m3_pool_mesh,
    m3_pool_joint,
    m3_pool_voxel,
    m3_pool_character,
    m3_pool_vehicle,
    m3_pool_soft,
    m3_pool_hull,
    m3_pool_heightField,
    m3_pool_water,
    m3_pool_count
} m3StatePool;

const m3IdPool* m3StatePoolOf(const m3World* world, m3StatePool pool);

// How much of a world's state is in use. What lies past it, a place no create
// has reached, the pairs behind the last one, the nodes the tree has never
// taken, holds nothing. A snapshot's header carries it as it is here.
typedef struct m3StateCounts
{
    int32_t used[m3_pool_count];   // each pool's high-water mark
    int32_t queued[m3_pool_count]; // each pool's free ring
    int32_t pairs;
    int32_t nodes;
} m3StateCounts;

_Static_assert(sizeof(m3StateCounts) == 96, "the counts are 24 words, padding-free");

// How many elements an array holds, as a function of the capacities.
typedef enum m3Extent
{
    m3_extent_one,
    m3_extent_body,
    m3_extent_bodyName,
    m3_extent_shape,
    m3_extent_hull, // as many as shapes, like the next
    m3_extent_heightField,
    m3_extent_joint,
    m3_extent_pair,
    m3_extent_treeNode,
    m3_extent_voxel,
    m3_extent_voxelFace,
    m3_extent_mesh,
    m3_extent_character,
    m3_extent_vehicle,
    m3_extent_vehicleWheel,
    m3_extent_vehicleCurve,
    m3_extent_vehicleGear,
    m3_extent_soft,
    m3_extent_softAnchor,
    m3_extent_softTet,
    m3_extent_softParticle,
    m3_extent_softEdge,
    m3_extent_water,
    m3_extent_fragmentEvent,
    m3_extent_fragmentRecipe,
    // Fixed per-slot bounds, the ranges some checked values live in.
    m3_extent_wheelsPerVehicle,
    m3_extent_curvePerVehicle,
    m3_extent_gearsPerVehicle,
    m3_extent_particlesPerSoft,
    m3_extent_edgesPerSoft,
    m3_extent_tetsPerSoft,
    m3_extent_anchorsPerSoft,
} m3Extent;

// What a restore checks in an incoming block before any of it lands, so
// hostile snapshot bytes can never index out of bounds.
typedef enum m3Check
{
    m3_check_none,
    m3_check_index,       // int32 elements in [0, range)
    m3_check_indexOrNone, // int32 elements in [-1, range)
    m3_check_index16,     // uint16 elements below range
    m3_check_countEach,   // int32 elements in [0, range]
    m3_check_bool,        // uint8 elements 0 or 1
    m3_check_bodyType,    // uint8 elements below the body type count
    m3_check_shapeType,   // uint8 elements below the shape type count
    m3_check_jointType,   // uint8 elements below the joint type count
    m3_check_manifold,    // manifold point counts that fit, finite floats
    m3_check_pairKey,     // both shape indices of every pair key in range
    m3_check_treeNode,    // tree node links, leaf payloads, finite bounds
    m3_check_voxel,       // voxel chunk: finite cell size, a fill count that fits
    m3_check_finite32,    // every float of every element finite
    m3_check_finite64,    // every double of every element finite
    m3_check_transform,   // a double position and a float rotation, finite
    m3_check_bodyName,    // name slots of UTF-8 text, then zeros to the slot end
} m3Check;

#define M3_STATE_SNAPSHOT 0x01u // walked by snapshots and restores
#define M3_STATE_POINTER  0x02u // the field points at the array; else it is inline
#define M3_STATE_BORROWED 0x04u // allocated by its owner (an id pool, the tree), only walked
#define M3_STATE_RING     0x08u // an id pool's free ring: its entries travel in their order
#define M3_STATE_LINK     0x10u // int32 links, -1 in a slot never used; all else is zero there

typedef struct m3StateArray
{
    uint32_t offset;      // of the field in m3World
    uint32_t elementSize; // bytes per element (inline: bytes of the field)
    uint8_t extent;       // m3Extent
    uint8_t flags;
    uint8_t check; // m3Check, validated on restore
    uint8_t range; // m3Extent the checked values index into
} m3StateArray;

extern const m3StateArray m3_stateTable[];
extern const int32_t m3_stateTableCount;

// How many elements an extent holds: in use by the counts, or at the world's
// capacities where counts is NULL, which are set before any pool exists.
int64_t m3ExtentCount(const m3World* world, const m3StateCounts* counts, uint8_t extent);

// The pool whose places an extent goes by, or m3_pool_count for none.
m3StatePool m3ExtentPool(uint8_t extent);

#endif
