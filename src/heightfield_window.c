// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The height field window and its ghosts. Two fields share a corner where
// a border sample of one lies on a border sample of the other, whatever
// bodies they are on and however each is turned, so a seam needs no setup
// and no state: it is found again from the poses at every pair that
// reaches a border.

#include "heightfield_window.h"

#include "broad_phase.h"
#include "shape_bounds.h"
#include "shape_state.h"

#include <math.h>
#include <string.h>

// Samples this close are one corner: the linear slop, below which the
// edge flags call a step flat, and at most a quarter of a cell.
#define M3_HF_SEAM_TOLERANCE 0.005f

// The other fields one window looks at, the lowest shape slots first. Up
// to three meet a grid's corner in a level; the rest is room for overlaps.
#define M3_HF_SEAM_FIELDS 8

#define M3_HF_BORDER_CORNERS (4 * M3_HF_WINDOW)

typedef struct Window
{
    const m3World* world;
    m3HfWindowBuffer* buffer;
    int32_t vertCount;
    int32_t triCount;
    int32_t ghostCells;
} Window;

// A cell's two triangles from its corners a (x, z), b (x + 1, z),
// c (x + 1, z + 1) and d (x, z + 1), split as m3HeightFieldCellTris does.
static void AddCell(Window* w, bool even, const uint16_t corner[4], uint8_t group)
{
    const uint16_t a = corner[0];
    const uint16_t b = corner[1];
    const uint16_t c = corner[2];
    const uint16_t d = corner[3];
    const uint16_t split[2][6] = {{b, a, d, b, d, c}, {a, c, b, a, d, c}};
    memcpy(&w->buffer->tris[(size_t)(3 * w->triCount)], split[even ? 1 : 0], sizeof(split[0]));
    w->buffer->groups[w->triCount] = group;
    w->buffer->groups[w->triCount + 1] = group;
    w->triCount += 2;
}

// Whether a sample is on its field's border.
M3_NODISCARD static bool OnBorder(const m3HeightFieldData* hf, int32_t x, int32_t z)
{
    return x == 0 || z == 0 || x == hf->nx - 1 || z == hf->nz - 1;
}

// Whether two fields or more are alive.
M3_NODISCARD static bool SeveralFields(const m3World* world)
{
    const m3IdPool* pool = &world->heightFields.hfPool;
    return pool->maxIndex - pool->freeCount - pool->retiredCount > 1;
}

// The window's corners on the field's border, by their vertex.
typedef struct BorderCorners
{
    uint16_t vert[M3_HF_BORDER_CORNERS];
    int32_t count;
} BorderCorners;

static void GatherBorder(const m3HeightFieldData* hf, m3HfCells cells, BorderCorners* border)
{
    int32_t wx = cells.x1 - cells.x0 + 2;
    border->count = 0;
    for (int32_t z = cells.z0; z <= cells.z1 + 1; ++z)
    {
        for (int32_t x = cells.x0; x <= cells.x1 + 1; ++x)
        {
            if (OnBorder(hf, x, z))
            {
                border->vert[border->count++] = (uint16_t)((z - cells.z0) * wx + (x - cells.x0));
            }
        }
    }
}

// The other fields whose bounds reach the border corners' box.
typedef struct NeighborQuery
{
    const m3World* world;
    int32_t hfShape;
    int32_t otherShape;
    m3Aabb3d box;
    int32_t shapes[M3_HF_SEAM_FIELDS]; // ascending
    int32_t count;
} NeighborQuery;

// Whether a field goes on where hfShape ends, for otherShape: a sensor and
// a solid field do not make one ground, and neither do a field otherShape
// collides with and one it passes through.
M3_NODISCARD static bool Continues(const NeighborQuery* q, int32_t shape)
{
    const m3Shapes* sh = &q->world->shapes;
    if (shape == q->hfShape || sh->shapeType[shape] != (uint8_t)m3_heightFieldShape ||
        sh->shapeSensor[shape] != sh->shapeSensor[q->hfShape] ||
        !m3PairAllowed(q->world, shape, q->otherShape))
    {
        return false;
    }
    // The tree's boxes follow its history; the bounds follow the pose.
    m3Aabb3d box = m3ShapeBounds(q->world, shape);
    for (int32_t k = 0; k < 3; ++k)
    {
        if (box.lo[k] > q->box.hi[k] || box.hi[k] < q->box.lo[k])
        {
            return false;
        }
    }
    return true;
}

// Keeps the lowest slots in order, whatever order the tree offers them in.
M3_NODISCARD static bool NeighborHit(int32_t shape, void* context)
{
    NeighborQuery* q = (NeighborQuery*)context;
    if (!Continues(q, shape))
    {
        return true;
    }
    int32_t at = q->count;
    while (at > 0 && q->shapes[at - 1] > shape)
    {
        at -= 1;
    }
    if (at == M3_HF_SEAM_FIELDS)
    {
        return true;
    }
    if (q->count < M3_HF_SEAM_FIELDS)
    {
        q->count += 1;
    }
    for (int32_t k = q->count - 1; k > at; --k)
    {
        q->shapes[k] = q->shapes[k - 1];
    }
    q->shapes[at] = shape;
    return true;
}

static void FindNeighbors(const Window* w, const BorderCorners* border, NeighborQuery* q)
{
    m3Transform xf = m3ShapeWorldTransform(w->world, q->hfShape);
    q->box = (m3Aabb3d){{1.0e30, 1.0e30, 1.0e30}, {-1.0e30, -1.0e30, -1.0e30}};
    q->count = 0;
    for (int32_t i = 0; i < border->count; ++i)
    {
        m3Vec3 r = m3RotateVec3(xf.q, w->buffer->verts[border->vert[i]]);
        const double p[3] = {xf.p.x + (double)r.x, xf.p.y + (double)r.y, xf.p.z + (double)r.z};
        for (int32_t k = 0; k < 3; ++k)
        {
            q->box.lo[k] = p[k] < q->box.lo[k] ? p[k] : q->box.lo[k];
            q->box.hi[k] = p[k] > q->box.hi[k] ? p[k] : q->box.hi[k];
        }
    }
    m3TreeQueryMask(&w->world->broadphase.tree, q->box.lo, q->box.hi, M3_PROXY_STATIC, NeighborHit,
                    q);
}

// The samples of a neighbor that lie on the window's border corners.
typedef struct SharedCorners
{
    int32_t x[M3_HF_BORDER_CORNERS];
    int32_t z[M3_HF_BORDER_CORNERS];
    uint16_t vert[M3_HF_BORDER_CORNERS];
    int32_t count;
} SharedCorners;

// A point of frame from in frame to.
static m3Vec3 Between(const m3Transform* from, const m3Transform* to, m3Vec3 p)
{
    m3Vec3 apart = {(float)(from->p.x - to->p.x), (float)(from->p.y - to->p.y),
                    (float)(from->p.z - to->p.z)};
    return m3InvRotateVec3(to->q, m3Add3(m3RotateVec3(from->q, p), apart));
}

static m3Vec3 Sample(const m3HeightFieldData* hf, int32_t x, int32_t z)
{
    return (m3Vec3){(float)x * hf->cellSize, hf->heights[z * hf->nx + x], (float)z * hf->cellSize};
}

static void MatchCorners(const Window* w, const BorderCorners* border, float ownCell,
                         const m3Transform* xfOwn, const m3Transform* xfNext,
                         const m3HeightFieldData* next, SharedCorners* shared)
{
    float inv = 1.0f / next->cellSize;
    float tolerance = m3MinF(M3_HF_SEAM_TOLERANCE, 0.25f * m3MinF(ownCell, next->cellSize));
    shared->count = 0;
    for (int32_t i = 0; i < border->count; ++i)
    {
        m3Vec3 p = Between(xfOwn, xfNext, w->buffer->verts[border->vert[i]]);
        int32_t x = m3CellFromF(floorf(p.x * inv + 0.5f), -1.0f);
        int32_t z = m3CellFromF(floorf(p.z * inv + 0.5f), -1.0f);
        if (x < 0 || z < 0 || x >= next->nx || z >= next->nz || !OnBorder(next, x, z))
        {
            continue;
        }
        m3Vec3 apart = m3Sub3(p, Sample(next, x, z));
        if (m3Dot3(apart, apart) <= tolerance * tolerance)
        {
            shared->x[shared->count] = x;
            shared->z[shared->count] = z;
            shared->vert[shared->count] = border->vert[i];
            shared->count += 1;
        }
    }
}

// The window's vertex for a neighbor's sample: the shared corner's, or a
// new one in the window's frame.
static uint16_t GhostVertex(Window* w, const SharedCorners* shared, const m3Transform* xfOwn,
                            const m3Transform* xfNext, const m3HeightFieldData* next, int32_t x,
                            int32_t z)
{
    for (int32_t i = 0; i < shared->count; ++i)
    {
        if (shared->x[i] == x && shared->z[i] == z)
        {
            return shared->vert[i];
        }
    }
    w->buffer->verts[w->vertCount] = Between(xfNext, xfOwn, Sample(next, x, z));
    return (uint16_t)w->vertCount++;
}

// Whether an earlier shared corner than the i-th touches the cell too, so
// that its ghost is in already.
M3_NODISCARD static bool CellTaken(const SharedCorners* shared, int32_t i, int32_t cx, int32_t cz)
{
    for (int32_t k = 0; k < i; ++k)
    {
        if (shared->x[k] >= cx && shared->x[k] <= cx + 1 && shared->z[k] >= cz &&
            shared->z[k] <= cz + 1)
        {
            return true;
        }
    }
    return false;
}

static void AddGhosts(Window* w, const SharedCorners* shared, const m3Transform* xfOwn,
                      const m3Transform* xfNext, const m3HeightFieldData* next)
{
    for (int32_t i = 0; i < shared->count; ++i)
    {
        for (int32_t c = 0; c < 4; ++c)
        {
            int32_t cx = shared->x[i] - 1 + (c & 1);
            int32_t cz = shared->z[i] - 1 + (c >> 1);
            if (cx < 0 || cz < 0 || cx > next->nx - 2 || cz > next->nz - 2 ||
                !m3HeightFieldCellOpen(next, cx, cz) || CellTaken(shared, i, cx, cz) ||
                w->ghostCells == M3_HF_GHOST_CELLS)
            {
                continue;
            }
            const uint16_t corner[4] = {
                GhostVertex(w, shared, xfOwn, xfNext, next, cx, cz),
                GhostVertex(w, shared, xfOwn, xfNext, next, cx + 1, cz),
                GhostVertex(w, shared, xfOwn, xfNext, next, cx + 1, cz + 1),
                GhostVertex(w, shared, xfOwn, xfNext, next, cx, cz + 1),
            };
            AddCell(w, (cx + cz) % 2 == 0, corner, 0);
            w->ghostCells += 1;
        }
    }
}

static void AddSeams(Window* w, int32_t hfShape, int32_t otherShape, m3HfCells cells)
{
    const m3World* world = w->world;
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[hfShape]];
    if (!SeveralFields(world) ||
        (cells.x0 > 0 && cells.z0 > 0 && cells.x1 < hf->nx - 2 && cells.z1 < hf->nz - 2))
    {
        return;
    }
    BorderCorners border;
    GatherBorder(hf, cells, &border);
    NeighborQuery near;
    near.world = world;
    near.hfShape = hfShape;
    near.otherShape = otherShape;
    FindNeighbors(w, &border, &near);
    m3Transform xfOwn = m3ShapeWorldTransform(world, hfShape);
    for (int32_t i = 0; i < near.count; ++i)
    {
        int32_t shape = near.shapes[i];
        const m3HeightFieldData* next =
            &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
        m3Transform xfNext = m3ShapeWorldTransform(world, shape);
        SharedCorners shared;
        MatchCorners(w, &border, hf->cellSize, &xfOwn, &xfNext, next, &shared);
        AddGhosts(w, &shared, &xfOwn, &xfNext, next);
    }
}

int32_t m3HeightFieldWindow(const m3World* world, int32_t hfShape, int32_t otherShape,
                            m3HfCells cells, m3HfWindowBuffer* buffer, m3MeshData* window)
{
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[hfShape]];
    int32_t wx = cells.x1 - cells.x0 + 2; // window corners per axis
    int32_t wz = cells.z1 - cells.z0 + 2;
    Window w = {world, buffer, wx * wz, 0, 0};
    for (int32_t z = 0; z < wz; ++z)
    {
        for (int32_t x = 0; x < wx; ++x)
        {
            buffer->verts[z * wx + x] = Sample(hf, cells.x0 + x, cells.z0 + z);
        }
    }
    for (int32_t z = 0; z + 1 < wz; ++z)
    {
        for (int32_t x = 0; x + 1 < wx; ++x)
        {
            uint8_t paint = m3HeightFieldCellByte(hf, cells.x0 + x, cells.z0 + z);
            if (paint == M3_HEIGHTFIELD_HOLE)
            {
                continue; // a hole: no triangles
            }
            const uint16_t corner[4] = {(uint16_t)(z * wx + x), (uint16_t)(z * wx + x + 1),
                                        (uint16_t)((z + 1) * wx + x + 1),
                                        (uint16_t)((z + 1) * wx + x)};
            AddCell(&w, ((cells.x0 + x) + (cells.z0 + z)) % 2 == 0, corner, paint);
        }
    }
    int32_t own = w.triCount;
    if (own > 0)
    {
        AddSeams(&w, hfShape, otherShape, cells);
    }
    memset(window, 0, sizeof(*window));
    window->vertexCount = w.vertCount;
    window->triangleCount = w.triCount;
    window->vertices = buffer->verts;
    window->indices = buffer->tris;
    window->edgeFlags = buffer->flags;
    window->materialCount = hf->materialCount; // the groups ride the contact points
    window->triMaterials = buffer->groups;
    m3BakeMeshEdgeFlags(window, buffer->bake);
    return own;
}

bool m3HeightFieldAtBorder(const m3World* world, int32_t hfShape, int32_t body)
{
    if (!SeveralFields(world))
    {
        return false;
    }
    if (world->bodies.types[body] != (uint8_t)m3_dynamicBody)
    {
        return true; // only a dynamic body knows its extent
    }
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[hfShape]];
    m3Transform xf = m3ShapeWorldTransform(world, hfShape);
    const m3Transform* at = &world->bodies.transforms[body];
    m3Vec3 rlc = m3RotateVec3(at->q, world->bodies.localCenters[body]);
    m3Vec3 c = m3InvRotateVec3(xf.q, (m3Vec3){(float)(at->p.x + (double)rlc.x - xf.p.x),
                                              (float)(at->p.y + (double)rlc.y - xf.p.y),
                                              (float)(at->p.z + (double)rlc.z - xf.p.z)});
    // A window goes one cell past the shape's cells; the other two are
    // room for rounding.
    float reach = world->bodies.maxExtents[body] + M3_AABB_MARGIN + 3.0f * hf->cellSize;
    return c.x - reach < 0.0f || c.z - reach < 0.0f ||
           c.x + reach > (float)(hf->nx - 1) * hf->cellSize ||
           c.z + reach > (float)(hf->nz - 1) * hf->cellSize;
}
