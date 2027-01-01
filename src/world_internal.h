// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The world: SoA body state in persistent arrays (every one of them a
// future M3_BLOCK in the snapshot walker), the id pool behind body
// handles, the per-step scratch stack, and the journal cursor. No
// pointers inside persistent state; slots cross-reference by index.
//
// Altered from Box3D's types.h.
// Theirs: what a manifold and its points hold, and a hull's half edges.
// Ours: all else.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_WORLD_INTERNAL_H
#define MAUL3D_SRC_WORLD_INTERNAL_H

#include "allocator.h"
#include "dynamic_tree.h"

#include "maul3d/body.h"
#include "maul3d/character.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"
#include "maul3d/vehicle.h"
#include "maul3d/world.h"

#include <string.h>

// (int32_t) from a float is UB on NaN and outside the int range:
// x86 gives INT_MIN, wasm TRAPS, and a mutated snapshot can carry a
// NaN into a heightfield gather (shape_data.c). Every grid-cell cast
// goes through this park-and-clamp. Legitimate
// values are bit-identical: no real grid nears two billion cells.
// nanPark picks which way a poisoned bound falls so lo/hi ranges
// come out EMPTY, never huge.
static inline int32_t m3CellFromF(float f, float nanPark)
{
    f = f != f ? nanPark : f;
    f = f < -2.0e9f ? -2.0e9f : (f > 2.0e9f ? 2.0e9f : f);
    return (int32_t)f;
}

// What a create internal returns instead of a slot, the negative status
// of the refusal: the def failed its checks (the caller's bug, or a
// damaged tape on replay), held a value past a published bound, or a pool
// had no room. M3_CREATE_HELD is m3_errorLimit for a bound the world's
// other shapes and joints decide, a body's total mass or a joint's lever
// ratio, which counts no misuse.
#define M3_CREATE_INVALID ((int32_t)m3_errorInvalid)
#define M3_CREATE_LIMIT   ((int32_t)m3_errorLimit)
#define M3_CREATE_FULL    ((int32_t)m3_errorCapacity)
#define M3_CREATE_HELD    (-100)

// Bumped on any change that alters simulation behavior (solver math,
// integration order, constants). It is part of the snapshot config hash,
// so a snapshot from another behavior revision is refused instead of
// silently diverging.
#define M3_SOLVER_REV 56

// Def cookies: a def that did not come from its m3Default*Def factory
// is rejected loudly (the Maul2D pattern).
#define M3_COOKIE       0x4D33u // 'M3'
#define M3_WORLD_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3WorldDef) << 8)))
#define M3_BODY_COOKIE  ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3BodyDef) << 8) ^ 1))
#define M3_SHAPE_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3ShapeDef) << 8) ^ 2))

// Fat AABB margin: pairs exist slightly before touch so speculative
// contacts have something to work with.
#define M3_AABB_MARGIN (4.0f * 0.005f)

// How far apart two bodies may be that a contact holds because they meet
// within the step (contact_meet.c). The broadphase reaches as far along the
// way of a moving hull.
#define M3_MEET_REACH 0.25f

// Hard ceiling on substeps per step, enforced at the public wall
// and the replay wall alike: far above any legitimate use,
// low enough that a flipped tape bit cannot buy a billion substeps.

// Debug names: journaled and snapshot like userData, NEVER
// hashed (a name moves no matter).
// Each slot holds the name's bytes, then zeros to its end, so its last
// byte is always zero.
#define M3_BODY_NAME_CAPACITY (M3_MAX_BODY_NAME_BYTES + 1)

// Immutable interned hull data (lifetime 3): vertices, face planes,
// and face vertex loops for the SAT, plus unit-density mass
// properties. Content-deduplicated on intern; shapes reference by
// index and refcount. Fixed arrays keep it one snapshot block.
// Euler-consistent worst case for 24 vertices: a simplicial hull has
// F = 2V - 4 = 44 faces and E = 3V - 6 = 66 edges (132 half edges).
// Sized so no valid 24-vertex hull can ever overflow the fixed block.
// The parity caps. Euler for V = 64: F <= 2V - 4 = 124,
// half-edges <= 6V - 12 = 372. Geometry is create-time state the
// hash covers by INDEX, so raising the caps moves no hash; only
// the snapshot block size.
#define M3_HULL_MAX_VERTS        64
#define M3_HULL_MAX_FACES        124
#define M3_HULL_MAX_FACE_INDICES 372
#define M3_HULL_MAX_HALF_EDGES   372
// NOLINTNEXTLINE(misc-redundant-expression): two limits that must agree
_Static_assert(M3_MAX_CAST_POINTS == M3_HULL_MAX_VERTS, "a cast sweeps at most a hull's vertices");

// Half-edge adjacency (the Gauss-map edge query reads the two faces
// flanking every edge). Twins sit at 2k and 2k+1 by construction.
typedef struct m3HullHalfEdge
{
    uint16_t twin; // half-edge indices outgrow a byte at 64 verts
    uint16_t next;
    uint8_t origin; // vertex (< 64) and face (< 124) stay bytes
    uint8_t face;
} m3HullHalfEdge;

typedef struct m3HullData
{
    int32_t vertexCount;
    int32_t faceCount;
    int32_t indexCount;
    float unitMass;        // at density one
    m3Vec3 unitCom;        // body-local centroid
    m3Mat3 unitInertiaCom; // at density one, about the centroid
    m3Vec3 vertices[M3_HULL_MAX_VERTS];
    m3Vec3 faceNormals[M3_HULL_MAX_FACES];
    float faceOffsets[M3_HULL_MAX_FACES];
    uint8_t faceVertCounts[M3_HULL_MAX_FACES];
    uint16_t faceVertStart[M3_HULL_MAX_FACES]; // offsets reach 372
    uint8_t faceIndices[M3_HULL_MAX_FACE_INDICES];
    int32_t edgeCount; // half-edge count (twice the undirected edges)
    m3HullHalfEdge edges[M3_HULL_MAX_HALF_EDGES];
    m3Vec3 center; // vertex centroid, orients the edge separation
} m3HullData;

_Static_assert(sizeof(m3HullData) == 5808, "hull data must be padding-free");

enum
{
    M3_BOX_EDGES = 12
};

// A hull that is a box, as its three axes (hull_box.c). DERIVED from the hull.
typedef struct m3HullBox
{
    float axisX[4]; // an axis in each of the first three lanes
    float axisY[4];
    float axisZ[4];
    float half[4];
    m3Vec3 center;
    float largest; // the largest coordinate of a corner, which sets how it was rounded
    uint8_t direction[M3_BOX_EDGES]; // the axis that each edge runs along
    int32_t isBox;                   // 0 for any other hull, which has nothing else here
} m3HullBox;

// Static triangle mesh content: immutable, heap-allocated per slot and
// sized by its counts (a fixed block at 65k triangles would cost
// megabytes per empty slot), with 16-bit vertex indices.

// Per-triangle surface material: a mesh carries up to eight
// entries (the public m3MeshSurfaceMaterial) and a byte per
// triangle naming one; count 0 means "use the shape material"
// everywhere.

typedef struct m3MeshData
{
    int32_t vertexCount;
    int32_t triangleCount;
    m3Vec3* vertices;
    uint16_t* indices; // CCW from outside
    // Bit k set = triangle edge k (vertex k to k+1) is CONVEX or a
    // boundary: a REAL contact feature. Clear = flat or concave: a
    // ghost candidate the welding filter may silence. Baked at
    // create time, deterministic.
    uint8_t* edgeFlags;
    // Material groups. materialCount 0 = the mesh defers to
    // its shape's material everywhere (canonical zeros throughout).
    int32_t materialCount;
    uint8_t* triMaterials; // one group index per triangle
    m3MeshSurfaceMaterial materials[M3_MAX_MESH_MATERIALS];
} m3MeshData;

// The fewest vertices a live mesh holds: create, replay and restore each
// refuse fewer.
#define M3_MESH_MIN_VERTICES 3

// Count-derived ownership: Alloc frees any old arrays and
// sizes new ones from the counts already in the struct; Free
// releases and zeroes. The snapshot read pass and every create
// and destroy path share these two gates.
M3_NODISCARD bool m3MeshDataAlloc(m3Heap* heap, m3MeshData* mesh);
void m3MeshDataFree(m3Heap* heap, m3MeshData* mesh);

// Bakes the edge flags. The scratch holds m3MeshEdgeScratchCount ints.
int32_t m3MeshEdgeScratchCount(const m3MeshData* mesh);
void m3BakeMeshEdgeFlags(m3MeshData* mesh, int32_t* scratch);

// Native heightfield content: immutable, count-derived raw
// samples, the low-memory terrain path beside meshes. The cell at
// (ix, iz) spans x in [ix, ix+1] * cellSize, z likewise, and
// splits into two CCW-from-above triangles along the ix+iz
// diagonal parity (a fixed, deterministic split).

typedef struct m3HeightFieldData
{
    int32_t nx;
    int32_t nz;
    float cellSize;
    float minHeight; // baked at create: the AABB floor
    float maxHeight; // baked at create: the AABB ceiling
    float* heights;  // nx * nz samples, row-major, x fastest
    // Paint, as m3HeightFieldShape_SetMaterials leaves it: per cell, x
    // fastest, a material group below materialCount (0 when there are
    // none) or M3_HEIGHTFIELD_HOLE, whose two triangles nothing meets.
    uint8_t* cellMaterials; // (nx - 1) * (nz - 1)
    int32_t materialCount;
    m3MeshSurfaceMaterial materials[M3_MAX_MESH_MATERIALS]; // zeros past the count
} m3HeightFieldData;

// A height field's cells, and one cell's paint byte.
static inline int32_t m3HeightFieldCellCount(const m3HeightFieldData* hf)
{
    return hf->nx > 1 && hf->nz > 1 ? (hf->nx - 1) * (hf->nz - 1) : 0;
}

static inline uint8_t m3HeightFieldCellByte(const m3HeightFieldData* hf, int32_t cx, int32_t cz)
{
    return hf->cellMaterials != NULL ? hf->cellMaterials[cz * (hf->nx - 1) + cx] : 0u;
}

// Whether a cell has its two triangles: false for a hole.
M3_NODISCARD static inline bool m3HeightFieldCellOpen(const m3HeightFieldData* hf, int32_t cx,
                                                      int32_t cz)
{
    return m3HeightFieldCellByte(hf, cx, cz) != M3_HEIGHTFIELD_HOLE;
}

// Count-derived ownership: Alloc sizes from the counts already in the
// struct, Free releases and zeroes.
// The grid rules every door holds a height field to (create, replay,
// restore): 2..M3_MAX_HEIGHTFIELD_SIZE samples a side, a finite positive
// cell size and finite samples, read as packed bytes. Sets the extremes.
m3Result m3HeightFieldSamplesCheck(int32_t nx, int32_t nz, float cellSize, const void* samples,
                                   float* minOut, float* maxOut);
M3_NODISCARD bool m3HeightFieldDataAlloc(m3Heap* heap, m3HeightFieldData* hf);
void m3HeightFieldDataFree(m3Heap* heap, m3HeightFieldData* hf);

// One cell's two triangles, split by diagonal parity: the one rule every
// consumer shares (contacts, rays, queries, draw, soft particles).
static inline void m3HeightFieldCellTris(const m3HeightFieldData* hf, int32_t cx, int32_t cz,
                                         m3Vec3 out[2][3])
{
    float cs = hf->cellSize;
    m3Vec3 a = {(float)cx * cs, hf->heights[cz * hf->nx + cx], (float)cz * cs};
    m3Vec3 b = {(float)(cx + 1) * cs, hf->heights[cz * hf->nx + cx + 1], (float)cz * cs};
    m3Vec3 c = {(float)(cx + 1) * cs, hf->heights[(cz + 1) * hf->nx + cx + 1],
                (float)(cz + 1) * cs};
    m3Vec3 d = {(float)cx * cs, hf->heights[(cz + 1) * hf->nx + cx], (float)(cz + 1) * cs};
    if ((cx + cz) % 2 == 0)
    {
        out[0][0] = a;
        out[0][1] = c;
        out[0][2] = b;
        out[1][0] = a;
        out[1][1] = d;
        out[1][2] = c;
    }
    else
    {
        out[0][0] = b;
        out[0][1] = a;
        out[0][2] = d;
        out[1][0] = b;
        out[1][1] = d;
        out[1][2] = c;
    }
}

// Whether a triangle's bounds overlap the box lo..hi.
M3_NODISCARD static inline bool m3TriangleTouchesBox(const m3Vec3 tri[3], m3Vec3 lo, m3Vec3 hi)
{
    m3Vec3 tlo = {m3MinF(tri[0].x, m3MinF(tri[1].x, tri[2].x)),
                  m3MinF(tri[0].y, m3MinF(tri[1].y, tri[2].y)),
                  m3MinF(tri[0].z, m3MinF(tri[1].z, tri[2].z))};
    m3Vec3 thi = {m3MaxF(tri[0].x, m3MaxF(tri[1].x, tri[2].x)),
                  m3MaxF(tri[0].y, m3MaxF(tri[1].y, tri[2].y)),
                  m3MaxF(tri[0].z, m3MaxF(tri[1].z, tri[2].z))};
    return !(thi.x < lo.x || tlo.x > hi.x || thi.y < lo.y || tlo.y > hi.y || thi.z < lo.z ||
             tlo.z > hi.z);
}

// Hands visit the terrain triangles whose bounds overlap the
// local-frame box lo..hi, two a cell in ascending cell order, until it
// returns false.
typedef bool m3TriangleVisit(const m3Vec3 tri[3], void* context);
void m3HeightFieldVisit(const m3HeightFieldData* hf, m3Vec3 lo, m3Vec3 hi, m3TriangleVisit* visit,
                        void* context);

// A path through a surface's frame: a point moving from start to end,
// carrying everything within reach of it, as a cast or a sweep does.
// Only the part up to fraction until counts.
typedef struct m3SurfacePath
{
    m3Vec3 start;
    m3Vec3 end;
    float reach;
    float until;
} m3SurfacePath;

// Narrows t0..t1 to where the coordinate s + t d lies within lo..hi.
// False when no part of t0..t1 does.
M3_NODISCARD static inline bool m3ClipSlab(double s, double d, double lo, double hi, double* t0,
                                           double* t1)
{
    if (d == 0.0)
    {
        return s >= lo && s <= hi;
    }
    double a = (lo - s) / d;
    double b = (hi - s) / d;
    double enter = a < b ? a : b;
    double leave = a < b ? b : a;
    *t0 = enter > *t0 ? enter : *t0;
    *t1 = leave < *t1 ? leave : *t1;
    return *t0 <= *t1;
}

// The terrain triangles a path may touch, handed to visit as
// m3HeightFieldVisit does, in ascending cell order, but only from the
// cells within reach of the path: each row of cells gets the stretch of
// the path that comes within reach of it, and the cells across that
// stretch's box. A path's cost follows its length, not its box: a
// diagonal across a grid tries a band of cells, not every cell. visit
// may lower path->until; each later row reads it. Hole cells are skipped,
// and cellOut, when not null, holds the index of the cell whose triangles
// visit is given.
void m3HeightFieldVisitPath(const m3HeightFieldData* hf, const m3SurfacePath* path,
                            m3TriangleVisit* visit, void* context, int32_t* cellOut);

// Static per-mesh BVH: median split on the longest centroid
// axis, ties broken by triangle index, leaves of up to four
// triangles. Derived acceleration data: NEVER snapshotted, never
// hashed; rebuilt deterministically wherever mesh content lands
// (create, journal replay, restore).
#define M3_MESH_BVH_LEAF 4
// Node budget per build: 2 * triCount, allocated exactly.

// Quantized node bounds: uint16 grid coordinates against
// the root box, rounded OUTWARD at build and the query rounded
// outward again at gather, so the visit set stays a superset of
// the exact overlaps (visiting more is legal, missing one never).
// Every consumer keeps its exact reject test, so results stay
// bit-identical to the float tree this replaces; 20 bytes per node
// instead of 36.
typedef struct m3MeshBvhNode
{
    uint16_t qlo[3];
    uint16_t qhi[3];
    int32_t right;  // internal: right child (left child = self + 1)
    uint16_t start; // leaf only: first slot in order[]
    uint16_t count; // leaf: triangle count; 0 marks an internal node
} m3MeshBvhNode;

typedef struct m3MeshBvh
{
    int32_t nodeCount;
    m3MeshBvhNode* nodes; // derived data: built at create and after
    uint16_t* order;      // restore, sized 2 * triCount and triCount
    m3Vec3 rootLo;        // the quantization frame
    m3Vec3 rootHi;        // float early-out: a query outside the root
                          // is FREE, not clamped onto the grid edge
    m3Vec3 quantScale;    // world-to-grid; 0 on a flat axis (always hits)
} m3MeshBvh;

// Builds the mesh's BVH. False, with the BVH empty, when an allocation is
// refused: an empty BVH gathers nothing, so the caller refuses its work.
M3_NODISCARD bool m3MeshBvhBuild(m3Heap* heap, m3MeshBvh* bvh, const m3MeshData* mesh);

// The element count of an array, for a call that takes a buffer's size.
#define M3_COUNT_OF(array) ((int32_t)(sizeof(array) / sizeof((array)[0])))

// The items a gather found, one bit per item id below
// M3_MAX_MESH_TRIANGLES, which every tree's ids are (m3MeshBvhBuildIn
// asserts it): the bits read in ascending order without a sort. 8 KiB,
// so a caller keeps one on its stack. Only the words from loWord to
// hiWord are written; the rest are never read.
typedef struct m3MeshBvhHits
{
    int32_t count;
    int32_t loWord;
    int32_t hiWord; // below loWord when nothing was found
    uint64_t words[(M3_MAX_MESH_TRIANGLES + 63) / 64];
} m3MeshBvhHits;

// Gather every triangle in a leaf whose box overlaps [lo, hi] (each
// triangle lives in exactly one leaf, so none is found twice). The
// result is a SUPERSET of the exact per-triangle overlaps: every
// consumer keeps its own exact reject test, so behavior stays
// bit-identical to the full scan this replaces. Read it in ascending
// order with m3MeshBvhFirstHit and m3MeshBvhNextHit.
void m3MeshBvhGather(const m3MeshBvh* bvh, m3Vec3 lo, m3Vec3 hi, m3MeshBvhHits* hits);
// The same for a path: every item in a leaf whose box comes within the
// path's reach of it up to path->until. A leaf off the path is left out
// even when the path's box holds it, so a long diagonal gathers a band
// of the tree, not all of it.
void m3MeshBvhGatherPath(const m3MeshBvh* bvh, const m3SurfacePath* path, m3MeshBvhHits* hits);
// Every item below count, as a tree-less mesh offers all its triangles.
void m3MeshBvhHitAll(m3MeshBvhHits* hits, int32_t count);

// The lowest item found at or above item, or -1 when none is.
static inline int32_t m3MeshBvhHitFrom(const m3MeshBvhHits* hits, int32_t item)
{
    int32_t w = item >> 6;
    uint64_t bits = 0;
    if (w < hits->loWord)
    {
        w = hits->loWord;
        bits = w <= hits->hiWord ? hits->words[w] : 0;
    }
    else if (w <= hits->hiWord)
    {
        bits = hits->words[w] & (~(uint64_t)0 << (item & 63));
    }
    while (bits == 0)
    {
        if (++w > hits->hiWord)
        {
            return -1;
        }
        bits = hits->words[w];
    }
    return (w << 6) + __builtin_ctzll(bits);
}

// The lowest item found, or -1.
static inline int32_t m3MeshBvhFirstHit(const m3MeshBvhHits* hits)
{
    return m3MeshBvhHitFrom(hits, 0);
}

// The next item found after item, or -1.
static inline int32_t m3MeshBvhNextHit(const m3MeshBvhHits* hits, int32_t item)
{
    return m3MeshBvhHitFrom(hits, item + 1);
}
void m3MeshBvhFree(m3Heap* heap, m3MeshBvh* bvh);

// Generalized build: a BVH over caller-supplied bounds (the mesh
// build wraps this with triangle boxes; the voxel surface feeds
// merged-box bounds). Count is capped at M3_MAX_MESH_TRIANGLES. False, with
// the BVH empty, when an allocation is refused.
M3_NODISCARD bool m3MeshBvhBuildBounds(m3Heap* heap, m3MeshBvh* bvh, const m3Vec3* los,
                                       const m3Vec3* his, int32_t count);

// The bytes of scratch a build over count bounds takes.
int32_t m3MeshBvhScratchBytes(int32_t count);

// Builds over count bounds (1 to M3_MAX_MESH_TRIANGLES) into storage the
// caller owns, allocating nothing: bvh->nodes holds 2 * count nodes,
// bvh->order count entries, and scratch m3MeshBvhScratchBytes(count)
// bytes. The build keeps its own copy of the bounds there, count los and then
// count his from the start, so a caller may write them there itself.
void m3MeshBvhBuildIn(m3MeshBvh* bvh, void* scratch, const m3Vec3* los, const m3Vec3* his,
                      int32_t count);

// The fragment events one step holds, and the island voxels their
// recipes hold together. Past either, the fracture still happens: a
// dropped event is counted, an oversized recipe is left out of its event.
#define M3_FRAGMENT_EVENT_CAP  256
#define M3_FRAGMENT_RECIPE_CAP 8192

// Voxel chunks: dense 16^3 occupancy + payload, one
// padding-free snapshot block per slot. STATE ends there; the
// merged-box surface and its BVH are derived (never snapshotted,
// never hashed, rebuilt wherever content lands).
#define M3_VOXEL_DIM   16
#define M3_VOXEL_COUNT (M3_VOXEL_DIM * M3_VOXEL_DIM * M3_VOXEL_DIM)
// One slot's surface tree: 2 * M3_MAX_VOXEL_SURFACE_BOXES nodes, then
// M3_MAX_VOXEL_SURFACE_BOXES order entries.
#define M3_VOXEL_TREE_BYTES                                                                        \
    (2 * M3_MAX_VOXEL_SURFACE_BOXES * (int32_t)sizeof(m3MeshBvhNode) +                             \
     M3_MAX_VOXEL_SURFACE_BOXES * (int32_t)sizeof(uint16_t))

typedef struct m3VoxelChunkData
{
    float cellSize;
    int32_t filledCount;
    uint8_t occupancy[M3_VOXEL_COUNT / 8];
    uint16_t payload[M3_VOXEL_COUNT];
    // Fill fraction: 255 = a whole voxel, 1 = a sliver; zero
    // never occurs on an occupied voxel (clearing is ClearVoxel's
    // job). Fill is a MASS and destruction property, never a
    // geometry property: a half-destroyed voxel still collides as
    // a full box, but its fragment weighs half.
    uint8_t fill[M3_VOXEL_COUNT];
} m3VoxelChunkData;

_Static_assert(sizeof(m3VoxelChunkData) == 8 + 512 + 8192 + 4096,
               "voxel chunk must be padding-free");

// Whether every cell's fill and payload agree with its occupancy as the
// library writes them: an occupied cell has a fill of 1 or more, and an
// empty one a fill and a payload of 0. It reads the three arrays as
// bytes, so a snapshot's unaligned copy can be checked where it lies.
M3_NODISCARD static inline bool m3VoxelCellsAgree(const uint8_t* occupancy, const uint8_t* payload,
                                                  const uint8_t* fill)
{
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        bool occupied = ((occupancy[v >> 3] >> (v & 7)) & 1u) != 0;
        bool agrees = occupied ? fill[v] != 0
                               : fill[v] == 0 && payload[2 * v] == 0 && payload[2 * v + 1] == 0;
        if (!agrees)
        {
            return false;
        }
    }
    return true;
}

typedef struct m3VoxelSurface
{
    int32_t boxCount;
    uint8_t boxLo[M3_MAX_VOXEL_SURFACE_BOXES][3]; // inclusive voxel coords
    uint8_t boxHi[M3_MAX_VOXEL_SURFACE_BOXES][3];
    // Seam welding: how many layers of voxels behind face k of box b
    // (-x,+x,-y,+y,-z,+z) are filled over the whole face, one after the
    // other, in this chunk and on into a welded neighbor; at most a chunk's
    // width. A face with any is interior geometry, and the box goes on that
    // far as a contact sees it.
    uint8_t boxCover[M3_MAX_VOXEL_SURFACE_BOXES][6];
    m3MeshBvh bvh;
} m3VoxelSurface;

M3_NODISCARD bool m3VoxelGet(const m3VoxelChunkData* chunk, int32_t x, int32_t y, int32_t z);
int32_t m3VoxelPack(m3VoxelChunkData* chunk, const uint8_t* voxels, const uint16_t* payload,
                    float cellSize);
// Whether a grid's surface merges into no more boxes than the world's
// voxel trees hold (voxelBoxLimit). A grid that does not is never
// landed, so every surface fits its tree.
M3_NODISCARD bool m3VoxelSurfaceFits(const m3World* world, const m3VoxelChunkData* chunk);

// Takes slot's tree storage when it has none; false when refused.
M3_NODISCARD bool m3VoxelTreeReserve(m3World* world, int32_t slot);

// Rebuilds slot's surface from its grid, which fits, the tree into the
// slot's storage: allocates nothing, so it never fails.
void m3VoxelSurfaceBuild(m3World* world, int32_t slot);
void m3VoxelBoxBounds(const m3VoxelSurface* surface, float cellSize, int32_t box, m3Vec3* lo,
                      m3Vec3* hi);
void m3VoxelBoxHull(const m3VoxelSurface* surface, float cellSize, int32_t box, m3HullData* out);

// Geometry is one padding-free 32-byte record per shape, interpreted
// by type: sphere {v=center, s=radius}, plane {v=normal, s=offset},
// hull {v=box half extents for the journaled rebuild, s unused},
// capsule {v=point1, v2=point2, s=radius}.
typedef struct m3ShapeGeom
{
    m3Vec3 v;  // sphere center | plane normal | box half extents | capsule p1
    float s;   // radius | offset | unused | radius
    m3Vec3 v2; // capsule p2
    float s2;  // reserved
} m3ShapeGeom;

_Static_assert(sizeof(m3ShapeGeom) == 32, "shape geom must be padding-free");

// One contact point: anchors are measured from each body's center in
// world orientation (float is exact enough near contact), impulses are
// the warm-start payload that persists across steps and through the
// snapshot. Padding-free by construction.
typedef struct m3ManifoldPoint
{
    m3Vec3 anchorA;
    m3Vec3 anchorB;
    float separation; // negative = penetration, positive = speculative
    float normalImpulse;
    uint16_t id;    // feature id (spheres have exactly one feature: 0)
    uint16_t flags; // bit 0: persisted (impulses carried this rebuild); bit 1, of a
                    // pair's first point: a further manifold had no room; bits 12
                    // to 15: a mesh's material group
} m3ManifoldPoint;

_Static_assert(sizeof(m3ManifoldPoint) == 36, "manifold point must be padding-free");

// Up to four contact points: a hull face on a plane or a face
// pair needs four; spheres use one. Feature ids identify points across
// rebuilds for the warm-start carry.
#define M3_MANIFOLD_MAX_POINTS 4

typedef struct m3Manifold
{
    m3Vec3 normal; // from shape A to shape B, world frame
    int32_t pointCount;
    // Central friction warm-start payload: stored in the
    // WORLD frame so the next step's tangent basis re-projects it.
    // The rolling row warm-starts every substep from here too.
    m3Vec3 frictionImpulse;
    float twistImpulse;
    m3Vec3 rollingImpulse;
    m3ManifoldPoint points[M3_MANIFOLD_MAX_POINTS];
} m3Manifold;

_Static_assert(sizeof(m3Manifold) == 188, "manifold must be padding-free");

// The bodies' poses at the last full test of a contact of two hulls or of a
// hull and a plane, and the separations it found: from these the contact goes on (kept_contact.c).
// All zeros where a pair keeps none.
typedef struct m3FullTest
{
    m3Quat rotationA;
    m3Quat rotationB;
    m3Vec3 between; // from A's center of mass to B's
    float separations[M3_MANIFOLD_MAX_POINTS];
} m3FullTest;

_Static_assert(sizeof(m3FullTest) == 60, "full test must be padding-free");

// Whether a pair's contact goes on from this test: a rotation is never zeros.
M3_NODISCARD static inline bool m3KeepsContact(const m3FullTest* test)
{
    m3Quat q = test->rotationA;
    return q.x != 0.0f || q.y != 0.0f || q.z != 0.0f || q.w != 0.0f;
}

// Where a collide puts what it finds beside a pair's first manifold: room
// for M3_MAX_FURTHER (further.h), how many there are, and how far apart one
// may be (m3FurtherReach).
typedef struct m3FurtherList
{
    m3Manifold* manifolds;
    int32_t count;
    float reach;
} m3FurtherList;

// Bodies: the id pool and parallel SoA state, hot fields first.
typedef struct m3Bodies
{
    int32_t bodyCapacity;
    // Body identity.
    m3IdPool bodyPool;
    // SoA body state, hot fields first. All persistent, all walked by
    // the snapshot.
    m3Transform* transforms;
    m3Vec3* linearVelocities;
    m3Vec3* angularVelocities;
    float* invMass;
    m3Mat3* invInertiaLocal; // inverse inertia about the COM, body frame
    m3Mat3* inertiaLocal;    // forward tensor about the COM, body frame
    // The principal moments, largest first, and the rotation from the
    // principal frame to the body frame; the free rotation reads them.
    m3Vec3* principalMoments;
    m3Quat* principalFrames;
    m3Vec3* localCenters; // center of mass in the body frame
    float* gravityScales;
    float* linearDamping;
    float* angularDamping;
    uint8_t* types;
    uint8_t* awake;    // 0 = sleeping (dynamic bodies only), frozen solid
    float* sleepTimes; // seconds below the sleep threshold
    // Derived, not state: how many narrowphase passes in a row found the
    // body still (static, or asleep) at the pose kept here, up to 2. A
    // pair of two bodies at 2 keeps its manifold (narrowphase.c); a
    // change to a body's shapes or center restarts its count.
    uint8_t* stillPasses;
    m3Transform* stillPose;
    // Whether the last pair update found the body awake and not static. Never state.
    uint8_t* wasHot;
    uint8_t* bulletFlags; // 1 = full continuous vs dynamics
    int8_t* dominance;    // contact dominance; 0 is the default
    float* minExtents;    // per body: thinnest shape measure (CCD trigger)
    float* maxExtents;    // per body: farthest point from the COM (CCD arc bound)
    float* windAreas;     // per body: the area the wind catches, volume over twice the reach
    uint64_t* userData;
    m3Vec3* bodyForce;         // host force accumulator: integrated
    m3Vec3* bodyTorque;        // each substep, cleared after the step,
                               // hashed only when nonzero
    uint8_t* bodyEnabled;      // Disabled = invisible everywhere
    uint8_t* bodyLocks;        // bits 0..2 linear xyz, 3..5 angular xyz,
                               // bit 6 allowFastRotation
    float* bodySleepThreshold; // per-body; default the world constant
    uint8_t* bodyCanSleep;     // 0 = never sleeps
    uint8_t* bodyHasTarget;    // kinematic servo pending (one step)
    m3Transform* bodyTarget;   // the servo pose
    int32_t* bodyIsland;       // OBSERVER ONLY: the island
                               // root labeled by the last step's
                               // census, -1 before any step. Never
                               // a snapshot block, never hashed.
    char* bodyNames;           // cap * M3_BODY_NAME_CAPACITY:
                               // journaled + snapshot, never hashed
    int32_t* bodyShapeHead;    // head of each body's shape list, -1 none
} m3Bodies;

// Shapes: the id pool and SoA state, with each shape's link into the
// interned hull, mesh, heightfield and voxel content.
typedef struct m3Shapes
{
    int32_t shapeCapacity;
    // Shape identity and SoA shape state (persistent, walked).
    m3IdPool shapePool;
    int32_t* shapeBody;
    uint8_t* shapeType;
    m3ShapeGeom* shapeGeom;
    float* shapeDensity;
    float* shapeFriction;
    float* shapeRestitution;
    uint8_t* shapeHitEvents;       // Emit hit events (default 0)
    m3Vec3* shapeLocalPos;         // compound offset (default zero)
    m3Quat* shapeLocalRot;         // compound rotation (default identity)
    uint8_t* shapeHasOffset;       // fast identity short-circuit
    m3Vec3* shapeSurfaceVel;       // conveyor speed (default zero)
    uint8_t* shapePreSolve;        // Run the pre-solve veto (default 0)
    float* shapeRollingResistance; // hashed only when nonzero
    uint64_t* shapeCategory;       // filters: hashed only when a
    uint64_t* shapeMask;           // value differs from its default
    int32_t* shapeGroup;
    uint64_t* shapeUserData;
    int32_t* shapeNext;       // next shape on the same body, -1 end
    int32_t* shapeHullIndex;  // interned hull slot, -1 for non-hulls
    int32_t* shapeMeshIndex;  // mesh slot, -1 for non-meshes
    int32_t* shapeVoxelIndex; // voxel chunk slot, -1 otherwise
    uint8_t* shapeSensor;     // 1 = overlap detector, never contact response
    int32_t* shapeHfIndex;
    // Derived: the live plane shapes in slot order. Planes stay out of
    // the tree, so every query that must see them walks this list.
    int32_t* planeShapes;
    int32_t planeCount;
} m3Shapes;

// The interned hull pool: immutable content, refcounted.
typedef struct m3Hulls
{
    // The interned hull pool (immutable content, refcounted).
    m3IdPool hullPool;
    // A slot takes its 5.8 KB with its first hull and keeps them for the next
    // one; NULL until then. Free slots are taken first, so a world holds as
    // many as it had different hulls at one time.
    m3HullData** hullData;
    m3HullBox* hullBoxes; // DERIVED: measured with each hull that a slot takes
    int32_t* hullRefCounts;
} m3Hulls;

// Static mesh slots: immutable content, refcounted, and each mesh's BVH
// (derived data, rebuilt on create and restore, never hashed).
typedef struct m3Meshes
{
    // Static mesh slots (immutable content, refcounted, no content
    // dedupe: meshes are big and user-authored).
    int32_t meshCapacity;
    m3IdPool meshPool;
    m3MeshData* meshData;
    int32_t* meshRefCounts;
    // slot (-1 none), from exact
    // grid-aligned transforms

    // Per-mesh static BVH: DERIVED data, never in the
    // snapshot or the hash. Rebuilt from mesh content on create and
    // on restore; the build is a pure function of the triangle set,
    // so twin worlds always agree bit for bit.
    struct m3MeshBvh* meshBvh;
} m3Meshes;

// Native heightfields: interned like meshes, one slot per shape.
typedef struct m3HeightFields
{
    // Native heightfields: interned like meshes, one slot
    // per shape capacity, count-derived content.
    m3IdPool hfPool;
    m3HeightFieldData* hfData;
    int32_t* hfRefCounts;
} m3HeightFields;

// Voxel chunk slots: the mesh-slot pattern plus the derived surface.
typedef struct m3Voxels
{
    // Voxel chunk slots: the mesh-slot pattern (pool,
    // refcounts, per-slot state block), plus the DERIVED surface.
    int32_t voxelCapacity;
    m3IdPool voxelPool;
    m3VoxelChunkData* voxelData;
    int32_t* voxelRefCounts;
    struct m3VoxelSurface* voxelSurface; // derived, not snapshot
    int32_t* voxelShape;                 // owning shape per slot, -1 free
    int32_t* voxelTwin;                  // derived: the next lower slot in its place, or -1
    int32_t* voxelNeighbors;             // derived: 6 welded slots per
    // Each slot's surface tree, M3_VOXEL_TREE_BYTES sized for
    // M3_MAX_VOXEL_SURFACE_BOXES boxes and taken when a chunk first lands in the
    // slot (NULL until then), so an edit, a fracture or a restore
    // rebuilds it in place and never asks the allocator. One build
    // scratch and one staging copy of a chunk serve every slot.
    void** voxelTrees;
    void* voxelTreeScratch;
    m3VoxelChunkData* voxelStage;
    // The most boxes a surface may merge into: M3_MAX_VOXEL_SURFACE_BOXES, which
    // the storage holds; a whitebox test lowers it to reach the refusal.
    int32_t voxelBoxLimit;
    uint64_t voxelEditsRefused;  // edits whose surface would pass the limit
    uint64_t voxelCarvesDropped; // explosion carves skipped for the same reason
} m3Voxels;

// A proxy's kind bits in the tree: its body's type, and whether it is a
// static surface (mesh or voxel chunk) that sweeps must always see.
#define M3_PROXY_STATIC    1u
#define M3_PROXY_KINEMATIC 2u
#define M3_PROXY_DYNAMIC   4u
#define M3_PROXY_SURFACE   8u

// The room of the candidate list, in pairs of the pair table: its boxes are fat,
// so in a dense heap it is over twice as long.
#define M3_CANDIDATES_PER_PAIR 4

// Broadphase: the fat-AABB tree and each shape's proxy.
typedef struct m3Broadphase
{
    // Broadphase: the fat-AABB tree (spheres only; infinite planes
    // stay out and take a dedicated pass), per-shape proxy ids, both
    // persistent snapshot state.
    m3Tree tree;
    int32_t* proxyIds; // M3_TREE_NULL for planes and dead shapes
    // Derived: every pair of overlapping leaves (static-static aside)
    // and the shapes whose leaf changed since the last update. A
    // restore clears candidatesFresh and the next update requeries.
    uint64_t* candidateKeys;
    uint8_t* moved;
    int32_t candidateCount;
    uint8_t candidatesFresh;
} m3Broadphase;

// Where the bodies were as the step began: the center of mass and the rotation of each one
// that could move then. The others are where they were, and only has says that of them.
typedef struct m3Starts
{
    const m3Pos3* centers;
    const m3Quat* rotations;
    const uint8_t* has;
} m3Starts;

// How a pair's contact changed in a step.
typedef enum m3Turn
{
    m3_turnNone,
    m3_turnBegan, // to touch
    m3_turnEnded,
    m3_turnNew, // the pair is new, until the contact pass has seen it
} m3Turn;

// Beside its turn: the pair's contact was made anew and may be again in the next step.
#define M3_TURN_REMADE 4u

// What a step's list of pairs changed: a turn a pair, and the keys of the pairs that
// touched and are gone, ascending. Both lie in the scratch.
typedef struct m3PairChanges
{
    uint8_t* turned;
    uint64_t* gone;
    int32_t goneCount;
    const int32_t* looked; // the places the contact pass went to, or NULL for all
    int32_t lookedCount;
} m3PairChanges;

// Contacts: candidate pairs in ascending key order and their manifolds
// (warm-start impulses live here, so this is snapshot state), last
// step's pairs for the impulse carry, the cold-pair harvest, and the
// pre-solve veto bookkeeping.
typedef struct m3Contacts
{
    // Candidate pairs in canonical ascending key order, and their
    // manifolds (persistent: warm-start impulses live here and ride
    // the snapshot).
    uint64_t* pairKeys;
    // The previous step's pairs, put here before the scan finds the new
    // ones: from both follows where each manifold goes (pair_list.h). Sized to
    // the pair capacity once at creation, so a step never allocates. Scratch only:
    // never snapshotted or hashed.
    uint64_t* stashPairKeys;
    int32_t stashPairCount;
    // The places of the hot pairs, ascending: what the passes of a step go through.
    // Made with the pairs in every step, and never state.
    int32_t* hotPairs;
    int32_t hotCount;
    // Whether the last step looked at every cold pair and kept its contact. Then the
    // next has nothing to do for them, until one comes or something about one changes.
    // Never state: zero is always right, and a restore comes to it with the frozen keys,
    // which it files anew.
    uint8_t coldQuiet;
    // Cold pairs: pairs whose every endpoint is cold (no awake dynamic
    // body) are harvested from the previous step's list and merged
    // back without re-querying the tree. Derived state: never
    // snapshotted; a restore, or a pair that finds no room, raises
    // pairsFullQuery and the next update rebuilds everything from the
    // tree.
    uint64_t* sleepingPairKeys;
    int32_t sleepingPairCount;
    uint8_t pairsFullQuery;
    uint8_t frozenDirty;
    uint8_t frozenChanged; // since the last pair update
    // Test hook: solve every contact with the scalar rows, the reference
    // the lane kernel must match bit for bit.
    uint8_t scalarRows;
    // Veto bookkeeping. stepVeto* collects what the live
    // callback vetoed this step (journal fodder); replayVeto* is
    // the pending recorded set the NEXT step must apply, consumed
    // by PrepareContacts and cleared by restore like events and by
    // the end of a replay.
    uint64_t* stepVetoKeys;
    int32_t stepVetoCount;
    uint64_t* replayVetoKeys;
    int32_t replayVetoCount;
    m3Manifold* manifolds;
    m3FullTest* tests; // of each pair, all zeros where it keeps no contact
    int32_t pairCount;
    int32_t pairCapacity;
    // The pair table is a heap by rank (pair_rank.h) while this step's pair
    // update has more pairs than it holds: each further pair either takes
    // the place of the one that ranks last or is dropped.
    uint8_t pairsHeaped;
    // The ranks of such a heap and of the frozen buffer's, in the scratch of
    // the pair update, the boxes they ask for with a flag for those that are
    // there, and the step it is for. Never state.
    uint32_t* pairRanks;
    uint32_t* frozenRanks;
    struct m3Aabb3d* rankBoxes;
    uint8_t* rankBoxed;
    float rankDt;
    // Pairs a step found and had no room for, cumulative, and those of them
    // from steps whose table had no room for bodies that come near. Counters, not state:
    // never hashed or snapshotted.
    uint64_t pairsDropped;
    uint64_t touchingDropped;
    // How a destroy finds its shape's pairs without a full scan. The
    // pairs where the shape is the lower slot are one run of the sorted
    // keys; the others are indexed here by their higher slot: slot s's
    // pair indices are pairsByHigh[highStarts[s]] up to the next slot's
    // start. Derived from the keys and built by the first destroy after
    // they change (pairIndexFresh); never state.
    int32_t* pairsByHigh;
    int32_t* highStarts;
    uint8_t pairIndexFresh;
    // Shape slots destroyed since the last pair update. The frozen buffer
    // only grows between updates, so the keys a slot's dead shape left
    // there are the ones below the buffer's length at its destroy,
    // frozenDeadBefore[s]; later ones are the slot's next shape's. The
    // next update drops the dead ones. Zero for a slot with none, and
    // frozenDeadCount counts the others. Never state: a restore clears it.
    int32_t* frozenDeadBefore;
    int32_t frozenDeadCount;
    // Further manifolds (further.h) in the order of their pairs, zero past
    // the count: state, as the manifolds are. NULL until the world has its
    // first shape of many pieces. furtherDropped is a counter, not state.
    uint64_t* furtherKeys;
    m3Manifold* furtherManifolds;
    int32_t furtherCount;
    int32_t furtherCapacity;
    uint64_t furtherDropped;
} m3Contacts;

// A generic joint's drive springs, one per axis: linear x, y, z then
// angular x, y, z. An axis that cannot carry a spring keeps zeros.
typedef struct m3GenericSprings
{
    float hertz[6];
    float dampingRatio[6];
    float target[6];
} m3GenericSprings;

// A generic joint's soft limits, one per axis as the springs are: past a
// limited axis's bound, a spring of this frequency and damping ratio
// pushes it back instead of a rigid stop. A zero frequency is a rigid
// limit, and an axis that is not limited keeps zeros.
typedef struct m3GenericLimitSoftness
{
    float hertz[6];
    float dampingRatio[6];
} m3GenericLimitSoftness;

// One axis's spring, as a setter and its journal record carry it.
typedef struct m3GenericSpring
{
    int32_t enable;
    float hertz;
    float dampingRatio;
    float target;
} m3GenericSpring;

// Joints: SoA arenas, all persistent snapshot state, and the per-body
// joint lists that drive the jointed-pair filter, the destroy cascade
// and island coupling.
typedef struct m3Joints
{
    // Generic 6-DOF state: packed modes (2 bits per axis,
    // linear 0..5, angular 6..11, motor axis 12..15) and per-axis
    // limit vectors. Folded into the hash only for generic-typed
    // joints.
    uint16_t* jointGenericModes;
    m3Vec3* jointGenLinLower;
    m3Vec3* jointGenLinUpper;
    m3Vec3* jointGenAngLower;
    m3Vec3* jointGenAngUpper;
    // Generic drive springs: which axes' springs are on (bits 0..5, in
    // the springs' axis order) and their values. Zero on every other
    // joint; folded into the hash only off that default.
    uint8_t* jointGenSpringOn;
    m3GenericSprings* jointGenSprings;
    m3GenericLimitSoftness* jointGenLimitSoft;
    // Pulley world anchors: fixed points the two rope
    // segments hang from, double like every world position. Folded
    // into the hash only for pulley-typed joints.
    m3Pos3* jointGroundA;
    m3Pos3* jointGroundB;
    m3IdPool jointPool;
    uint8_t* jointType;
    int32_t* jointBodyA;
    int32_t* jointBodyB;
    m3Vec3* jointLocalA;
    m3Vec3* jointLocalB;
    uint8_t* jointConnectedCollision;
    m3Vec3* jointImpulse;        // warm-start linear impulse
    m3Vec3* jointPerpImpulse;    // x, y = collinearity rows; z = motor
    m3Vec3* jointLimitImpulse;   // x = lower, y = upper, z = the spherical cone
    m3Vec3* jointAngularImpulse; // prismatic 3-DOF rotation lock
    m3Quat* jointFrameQA;        // joint frame in body A (axis = local z)
    m3Quat* jointFrameQB;
    uint8_t* jointFlags;        // bit0 limit, bit1 motor
    m3Vec3* jointBreak;         // X = max force, y = max torque, 0 = off
    m3Vec3* jointSpring;        // X = hertz, y = damping ratio (flags bit 3)
    float* jointTargetScalar;   // revolute angle or prismatic translation
    m3Quat* jointTargetQ;       // spherical rotation drive target
    m3Vec3* jointSpringImpulse; // warm payload: x scalar rows, xyz spherical
    m3Vec3* jointMotor;         // x = motorSpeed, y = maxMotorEffort, z = steer target;
                                // the motor joint keeps its pose offset here
    m3Vec3* jointLimits;        // x = lower, y = upper (the motor joint's budgets),
                                // z = cone angle or the pulley's rope constant
    int32_t* bodyJointHead;
    int32_t* jointNextA; // next joint in body A's list
    int32_t* jointNextB; // next joint in body B's list
    int32_t jointCapacity;
    m3JointBreakEvent* jointBreakEvents;
    int32_t jointBreakEventCount;
} m3Joints;

// Characters: the pool and per-slot state (config and the grounded story
// are simulation state).
typedef struct m3Characters
{
    // Joints: SoA arenas, all persistent snapshot state. The
    // warm-start impulse is simulation state (the architecture doc
    // names it); the body lists drive the jointed-pair contact
    // filter, the destroy cascade, and island coupling.
    // Characters: pool + per-slot state. Config floats and
    // the grounded story are all simulation state (hashed for live
    // slots, snapshotted, rolled back).
    int32_t characterCapacity;
    m3IdPool charPool;
    int32_t* charBody; // the internal kinematic body slot
    float* charRadius;
    float* charHalfHeight;
    float* charCosSlope;
    float* charSnap;
    float* charSkin;
    float* charStepHeight;
    uint8_t* charGrounded;
    m3Vec3* charGroundNormal;
    float* charMass;         // kilograms; scales push impulses
    float* charPushMax;      // heaviest pushable body / mass ratio
    int32_t* charGroundBody; // body slot under our feet, -1 none
    uint32_t* charGroundGen; // that body's generation when recorded
} m3Characters;

// Vehicles: pooled raycast vehicles; per-slot config, per-wheel arrays at
// slot * M3_MAX_VEHICLE_WHEELS + wheel, tank mode and the drivetrain.
typedef struct m3Vehicles
{
    // Vehicles: pooled raycast vehicles. Per-slot config plus
    // per-wheel arrays at slot * M3_MAX_VEHICLE_WHEELS + wheel. All
    // persistent simulation state: snapshotted, hashed for live
    // slots.
    int32_t vehicleCapacity;
    m3IdPool vehPool;
    int32_t* vehChassis;     // chassis body slot, -1 free
    uint32_t* vehChassisGen; // its generation at create
    int32_t* vehWheelCount;
    float* vehMaxSteer;
    float* vehDriveForce;
    float* vehBrakeForce;
    uint64_t* vehUserData;
    m3Vec3* vehWheelAnchor;
    m3Vec3* vehWheelDir;
    float* vehWheelRest;
    float* vehWheelTravel;
    float* vehWheelHertz;
    float* vehWheelZeta;
    float* vehWheelRadius;
    uint8_t* vehWheelFlags; // bit0 steerable, bit1 driven
    float* vehWheelBrake;
    // Tank mode: per-side throttles; mode 0 = the normal
    // single-throttle path.
    uint8_t* vehTrackMode;
    float* vehTrackLeft;
    float* vehTrackRight;
    float* vehLeanGain;
    float* vehWheelCompression; // last step's suspension state
    uint8_t* vehWheelContact;
    float* vehTireGrip; // friction circle scale
    float* vehThrottle; // command state, journaled
    float* vehSteer;
    float* vehBrake;
    float* vehWheelSpin; // accumulated spin angle, render state
    // The drivetrain: per-vehicle engine curve and gearbox.
    // Def fields land by journaled op; gear, clutch countdown, and
    // last engine speed are simulation state (snapshot always,
    // hashed only when a drivetrain is attached).
    uint8_t* vehDtActive;
    int32_t* vehDtCurveCount;
    float* vehDtCurveRpm;    // capacity * M3_MAX_DRIVETRAIN_CURVE_POINTS
    float* vehDtCurveTorque; // capacity * M3_MAX_DRIVETRAIN_CURVE_POINTS
    int32_t* vehDtGearCount;
    float* vehDtGearRatio; // capacity * M3_MAX_DRIVETRAIN_GEARS
    float* vehDtReverse;
    float* vehDtFinal;
    int32_t* vehDtDiffMode; // 0 open, 1 limited, 2 locked
    float* vehDtDiffCouple; // newtons per m/s of wheel disparity
    float* vehWheelLon;     // per wheel: last step's contact speed
                            // (cap * M3_MAX_VEHICLE_WHEELS); feeds
                            // the diff coupling, hashed only when a
                            // nonzero diff mode is attached
    float* vehDtShiftUp;
    float* vehDtShiftDown;
    int32_t* vehDtClutchSteps;
    uint8_t* vehDtAutoShift;
    int8_t* vehDtGear;    // -1 reverse, 0 neutral, 1..gearCount
    int32_t* vehDtClutch; // torque-cut countdown, steps
    float* vehDtRpm;      // engine speed from the last pass
} m3Vehicles;

// Soft bodies: XPBD particle lattices in fixed-size blocks per slot.
typedef struct m3SoftBodies
{
    // Soft bodies: XPBD particle lattices, fixed-size blocks
    // per slot (the snapshot walker's simplest shape). Positions
    // and previous positions in double like every body; all of it
    // persistent state, hashed for live slots only.
    int32_t softBodyCapacity;
    m3IdPool softPool;
    int32_t* softParticleCount;
    int32_t* softEdgeCount;
    float* softCompliance;
    float* softRadius;
    float* softGravityScale;
    uint64_t* softUserData;
    m3Pos3* softPos;    // cap * M3_MAX_SOFTBODY_PARTICLES
    m3Pos3* softPrev;   // cap * M3_MAX_SOFTBODY_PARTICLES
    float* softInvMass; // cap * M3_MAX_SOFTBODY_PARTICLES
    // Bend tethers: edges from softBendStart[slot] onward
    // solve with softBendCompliance[slot] instead of the stretch
    // compliance.
    int32_t* softBendStart;
    float* softBendCompliance;
    // Pressure: lattice dims + the create volume + target
    // multiplier; all folded off-default.
    uint16_t* softDimX;
    uint16_t* softDimY;
    uint16_t* softDimZ;
    float* softRestVolume;
    float* softPressure;
    // Tet volumes: four particle ids and a rest 6-volume per
    // tet, slot-strided like edges; count 0 = a lattice body.
    int32_t* softTetCount;
    uint16_t* softTetA;
    uint16_t* softTetB;
    uint16_t* softTetC;
    uint16_t* softTetD;
    float* softTetRestV6;
    // Bind-pose tether: the create positions and the clamp
    // radius; radius 0 = off and the bind block stays canonical
    // zeros.
    m3Pos3* softBindPos;
    float* softMaxDeviation;
    m3Vec3* softKick;    // pending explosion velocity kicks:
                         // integrated once next step, then zeroed,
                         // hashed only when nonzero (additive rule)
    uint16_t* softEdgeA; // cap * M3_MAX_SOFTBODY_EDGES
    uint16_t* softEdgeB;
    float* softEdgeRest;
    int32_t* softAnchorCount;    // per slot
    int32_t* softAnchorParticle; // cap * M3_MAX_SOFTBODY_ANCHORS
    int32_t* softAnchorBody;
    uint32_t* softAnchorGen;
    m3Vec3* softAnchorLocal;
    // Soft-to-soft anchors: lattice A's particle pinned to
    // lattice B's particle, released silently when EITHER side
    // dies.
    int32_t* softSoftCount;     // per slot (owner = LOWER slot)
    int32_t* softSoftParticleA; // cap * M3_MAX_SOFTBODY_ANCHORS
    int32_t* softSoftSlotB;
    uint32_t* softSoftGenB;
    int32_t* softSoftParticleB;
    // Whitebox tests only: 1 tests every particle against every shape,
    // with no cull. Neither state nor journaled.
    uint8_t softCullOff;
} m3SoftBodies;

// Water volumes: fixed slots of world-anchored boxes.
typedef struct m3WaterVolumes
{
    // Water volumes: fixed 8 slots, world-anchored boxes.
    // Hashed only while any volume is alive; fixed snapshot blocks.
    m3IdPool waterPool;
    m3Pos3 waterLo[M3_MAX_WATER_VOLUMES];
    m3Pos3 waterHi[M3_MAX_WATER_VOLUMES];
    float waterDensity[M3_MAX_WATER_VOLUMES];
    float waterLinDrag[M3_MAX_WATER_VOLUMES];
    float waterAngDrag[M3_MAX_WATER_VOLUMES];
    m3Vec3 waterFlow[M3_MAX_WATER_VOLUMES];
} m3WaterVolumes;

// Event streams: transient observers, never snapshotted.
typedef struct m3Events
{
    // Contact events (transient observers, never snapshotted;
    // cleared on step and on restore).
    m3ContactHitEvent* hitEvents; // hit events, transient observers
    int32_t hitEventCount;
    int32_t hitEventsDropped;
    m3BodyMoveEvent* moveEvents;
    int32_t moveEventCount;
    m3ContactBeginEvent* beginEvents;
    m3ContactEndEvent* endEvents;
    m3SensorBeginEvent* sensorBeginEvents;
    m3SensorEndEvent* sensorEndEvents;
    int32_t beginEventCount;
    int32_t endEventCount;
    // Fragment events: transient like every event stream;
    // cleared by the next step and by restore, never snapshotted.
    struct m3FragmentEvent* fragmentEvents;
    uint16_t* fragmentRecipe;
    int32_t fragmentEventCount;
    int32_t fragmentRecipeCount;
    int32_t fragmentDropped;
    int32_t sensorBeginEventCount;
    int32_t sensorEndEventCount;
} m3Events;

// The journal cursor over a caller-owned buffer.
typedef struct m3Recorder
{
    // transient (restore zeroes it, documented)

    // Journal cursor over a caller-owned buffer.
    uint8_t* journalBuffer;
    int64_t journalCapacity;
    int64_t journalCursor;
    int32_t journalActive;
    int32_t journalOverflow;
} m3Recorder;

// The world: global state and knobs, then one block per subsystem. Every
// array is described once in the state table (world_state.c).
typedef struct m3World
{
    // World-global state (snapshot header material).
    m3Vec3 gravity;
    // Tuning knobs: state, not config. They journal, they snapshot,
    // and they fold into the hash only off their defaults. The config
    // hash stays version + solver revision + precision + FP policy:
    // knobs must be replayable, and a config-hash knob would refuse the
    // journal instead.
    float contactHertz;
    float contactDampingRatio;
    float contactPushMaxSpeed;
    float restitutionThreshold;
    float maximumLinearSpeed;
    float maximumAngularSpeed; // rad/s spin cap
    uint8_t sleepEnabled;
    uint8_t continuousEnabled;
    float hitEventThreshold; // approach speed gate for hit events
    // Wind: a deterministic field. The gust phase
    // ACCUMULATES as state so a rollback resumes the same wave;
    // speed zero means no wind and nothing folds into the hash.
    m3Vec3 windDir;
    float windSpeed;
    float windGustHertz;
    float windGustScale;
    float windPhase;
    float windDrag; // the pull on rigid bodies toward the wind, per square meter
    uint64_t stepCount;
    m3Heap heap; // the def's allocator; every allocation of this world goes through it
    m3EnqueueTaskFunction* enqueueTask; // host threading hooks (never state)
    m3FinishTaskFunction* finishTask;
    void* userTaskContext;
    // Persistent bytes this world holds (arrays at create plus
    // count-derived content while it lives) and the step scratch
    // capacity; the scratch PEAK already rides m3Counters.
    int64_t memoryBytes;
    m3PreSolveFunction* preSolveFunction; // host wiring, never state (like the task hooks)
    void* preSolveContext;
    // Per-step scratch, never snapshotted.
    m3Stack scratch;
    float lastInvH; // last step's substep invH: readback scale,
    // Observer tail: profile and step statistics. NEVER
    // snapshot blocks, NEVER hash inputs; the walker and the hash
    // enumerate arrays explicitly and skip this region by design.
    m3Profile profile;            // last completed step
    int32_t lastIslandCount;      // last completed step
    int32_t lastColorCount;       // last completed step
    int32_t lastScratchPeak;      // bytes, last completed step
    uint64_t heldPushRetakeCount; // held pushes taken again in double, cumulative
    // Cumulative refusals; atomic access only (m3Refuse, m3MisuseCount).
    // Both counters are 8-byte aligned, which a 64-bit integer in a struct
    // is not on 32-bit x86, so their atomics are lock-free everywhere.
    alignas(8) volatile long long misuseCount;
    // Step and Draw calls in progress, host code included; atomic access
    // only (m3WorldEnter, m3WorldLeave, m3WorldBusy).
    alignas(8) volatile long long busyCount;

    m3Bodies bodies;
    m3Shapes shapes;
    m3Hulls hulls;
    m3Meshes meshes;
    m3HeightFields heightFields;
    m3Voxels voxels;
    m3Broadphase broadphase;
    m3Contacts contacts;
    m3Joints joints;
    m3Characters characters;
    m3Vehicles vehicles;
    m3SoftBodies softBodies;
    m3WaterVolumes water;
    m3Events events;
    m3Recorder recorder;
} m3World;

// The wind's velocity this step: its direction times its speed, the gust
// a sine of the accumulated phase. Zero while it does not blow.
static inline m3Vec3 m3WindVelocity(const m3World* world)
{
    if (!(world->windSpeed > 0.0f))
    {
        return (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    float gust = 1.0f + world->windGustScale * m3ComputeCosSin(world->windPhase).s;
    return m3MulSV3(world->windSpeed * gust, world->windDir);
}

// Restarts a body's stillness (bodies.stillPasses): its pairs rebuild
// their manifolds until it has sat still again. The kept pose becomes
// all ones, a NaN no live pose holds, so the next pass is a fresh start
// whether or not the body has moved.
static inline void m3RestartStillness(m3World* world, int32_t body)
{
    world->contacts.coldQuiet = 0;
    world->bodies.stillPasses[body] = 0;
    memset(&world->bodies.stillPose[body], 0xFF, sizeof(m3Transform));
}

// Whether a body is a bullet. The flag says so of a dynamic body only: a wall or a platform
// that has it is what it would be without.
M3_NODISCARD static inline bool m3IsBullet(const m3World* world, int32_t body)
{
    return world->bodies.bulletFlags[body] != 0 &&
           world->bodies.types[body] == (uint8_t)m3_dynamicBody;
}

// Whether two poses are the same bits.
M3_NODISCARD static inline bool m3SamePose(const m3Transform* a, const m3Transform* b)
{
    uint64_t x[5];
    uint64_t y[5];
    _Static_assert(sizeof(a->p) + sizeof(a->q) == sizeof(x), "a pose is five words");
    memcpy(x, &a->p, sizeof(a->p));
    memcpy(x + 3, &a->q, sizeof(a->q));
    memcpy(y, &b->p, sizeof(b->p));
    memcpy(y + 3, &b->q, sizeof(b->q));
    return ((x[0] ^ y[0]) | (x[1] ^ y[1]) | (x[2] ^ y[2]) | (x[3] ^ y[3]) | (x[4] ^ y[4])) == 0;
}

// The passes a body has to sit still for until its pairs keep their manifolds. The
// second bit of a count tells it (UpdateStillness).
enum
{
    M3_STILL = 2
};

// Restarts the stillness of a body that was put elsewhere while it stands or sleeps, or
// that sleeps again after it moved. One that is where it was keeps it.
static inline void m3MovedAtRest(m3World* world, int32_t body)
{
    if (!m3SamePose(&world->bodies.transforms[body], &world->bodies.stillPose[body]))
    {
        world->contacts.coldQuiet = 0;
        world->bodies.stillPasses[body] = 0;
    }
}

// Whether the body in slot index is a live character's own. A character
// owns its body and the capsule on it: they go with the character, and no
// call may destroy, retype, reshape or add to them on their own.
M3_NODISCARD static inline bool m3CharacterOwnsBody(const m3World* world, int32_t index)
{
    const m3Characters* c = &world->characters;
    for (int32_t i = 0; i < c->charPool.maxIndex; ++i)
    {
        if (c->charPool.alive[i] != 0 && c->charBody[i] == index)
        {
            return true;
        }
    }
    return false;
}

// The hull of a shape that holds one.
static inline const m3HullData* m3ShapeHull(const m3World* world, int32_t shape)
{
    return world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
}

// Whether a joint rests: one of its bodies is disabled, so it neither pushes nor couples
// the two, nor breaks.
M3_NODISCARD static inline bool m3JointRests(const m3World* world, int32_t joint)
{
    return world->bodies.bodyEnabled[world->joints.jointBodyA[joint]] == 0 ||
           world->bodies.bodyEnabled[world->joints.jointBodyB[joint]] == 0;
}

#endif // MAUL3D_SRC_WORLD_INTERNAL_H
