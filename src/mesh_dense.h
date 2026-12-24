// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts between a convex shape and more triangles than fit a list: a
// body over finely cut ground.

#ifndef MAUL3D_SRC_MESH_DENSE_H
#define MAUL3D_SRC_MESH_DENSE_H

#include "further.h"
#include "mesh_weld.h"

// Eight ways, an eighth of a turn apart, find every corner of a patch that
// is no blunter than a right angle and a half.
#define M3_DENSE_WAYS 8

// The nearest contact to a round shape, or to a capsule's end. Nothing of
// the ground lies nearer, so it is never the seam of two triangles.
typedef struct m3DenseNearest
{
    bool found;
    bool ghost;   // a neighboring field's, whose own pair holds it
    bool trusted; // a face's, which counts already
    float sep;
    int32_t key;
    uint16_t material;
    m3TriManifold local;
} m3DenseNearest;

// The manifold as it grows: the deepest contact, whose normal it has, the
// deepest point, and the points furthest out in fixed ways around it, which
// are the corners of the patch. A key says which contact or point it is and
// settles ties, so the order they come in does not matter.
typedef struct m3DenseManifold
{
    bool found;
    bool settled;                 // the normal is final: contacts only give points
    bool beside;                  // a near contact pushes neither this way nor one taken
    float reach;                  // how far apart such a one may be
    m3Vec3 taken[M3_MAX_FURTHER]; // the ways of the manifolds before this one
    int32_t takenCount;
    m3Vec3 normal;
    m3Vec3 seen; // the normal the points are taken for, and the plane across it
    m3Vec3 t1;
    m3Vec3 t2;
    float deepest;
    int32_t deepestKey;
    m3Vec3 point[M3_DENSE_WAYS + 1];
    float sep[M3_DENSE_WAYS + 1];
    float score[M3_DENSE_WAYS + 1];
    int32_t key[M3_DENSE_WAYS + 1]; // -1 for none
    uint16_t material[M3_DENSE_WAYS + 1];
    m3DenseNearest nearest[M3_PROBE_PARTS]; // a hull has none
} m3DenseManifold;

// One mesh, or one window of a height field, against the shape. A window
// that is one of several answers for its own cells; the others only claim.
typedef struct m3DenseSurface
{
    const m3MeshData* mesh;
    const m3MeshBvhHits* gather; // NULL for every triangle
    const m3MeshGhosts* ghosts;
    const m3MeshProbe* probe;
    const m3HeightFieldData* hf; // NULL for a mesh
    m3HfCells first;             // the window's cells
    m3HfCells own;
} m3DenseSurface;

void m3DenseBegin(m3DenseManifold* dense, float reach);
// Takes in a mesh's contacts, or a window's. The mesh's takes 24 KiB of
// stack for its lists, the window's a few hundred bytes.
void m3DenseAddMesh(m3DenseManifold* dense, const m3DenseSurface* surface);
void m3DenseAddWindow(m3DenseManifold* dense, const m3DenseSurface* surface);
// Whether everything has to be added once more, now that the normal is
// known: some points were left out, or taken, for another one.
M3_NODISCARD bool m3DenseAgain(m3DenseManifold* dense);
// Makes ready for a manifold in a further way, for which everything has to be
// added again. False when nothing pushes another way.
M3_NODISCARD bool m3DenseNext(m3DenseManifold* dense);
// The points, each once, in ascending id. Returns how many.
int32_t m3DensePoints(const m3DenseManifold* dense, m3Vec3 point[M3_DENSE_WAYS + 1],
                      float sep[M3_DENSE_WAYS + 1], uint16_t id[M3_DENSE_WAYS + 1],
                      uint16_t material[M3_DENSE_WAYS + 1]);

#endif // MAUL3D_SRC_MESH_DENSE_H
