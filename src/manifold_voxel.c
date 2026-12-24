// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A voxel chunk against a ball, a capsule or a hull: the boxes its cells
// are merged into, each seen as far as the solid behind its covered faces
// goes, and one contact from all that push as the deepest of them does.

#include "manifold.h"
#include "shape_state.h"
#include "voxel.h"
#include "voxel_coverage.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

// The shape that meets a voxel chunk, in the chunk's frame.
typedef struct VoxelOther
{
    uint8_t type;
    float radius;
    m3Vec3 s1; // a ball's center, or a capsule's ends
    m3Vec3 s2;
    const m3HullData* hull;
    m3Quat q;
    m3Vec3 p;
    m3Vec3 middle;
    m3Vec3 lo; // its bounds
    m3Vec3 hi;
    int32_t shape;
    uint32_t open; // the chunk's faces whose linked neighbor does not hold it back
} VoxelOther;

// A ball against a box, exactly.
static m3Manifold CollideBallBounds(m3Vec3 c, float radius, m3Vec3 lo, m3Vec3 hi)
{
    m3Manifold m;
    memset(&m, 0, sizeof(m));
    m3Vec3 closest = {m3ClampF(c.x, lo.x, hi.x), m3ClampF(c.y, lo.y, hi.y),
                      m3ClampF(c.z, lo.z, hi.z)};
    m3Vec3 d = m3Sub3(c, closest);
    float d2 = m3Dot3(d, d);
    if (d2 > 0.0f)
    {
        float dist = sqrtf(d2);
        float sep = dist - radius;
        if (sep <= M3_SPECULATIVE_DISTANCE)
        {
            m.normal = m3MulSV3(1.0f / dist, d);
            m.pointCount = 1;
            m.points[0].anchorA = closest;
            m.points[0].anchorB = m3Sub3(c, m3MulSV3(radius, m.normal));
            m.points[0].separation = sep;
        }
        return m;
    }
    // Center inside the box: the least-deep face is the exact minimum
    // translation (axis-aligned, so it is a six-way comparison, not an
    // iteration).
    float depth[6] = {c.x - lo.x, hi.x - c.x, c.y - lo.y, hi.y - c.y, c.z - lo.z, hi.z - c.z};
    int32_t face = 0;
    for (int32_t k = 1; k < 6; ++k)
    {
        if (depth[k] < depth[face])
        {
            face = k;
        }
    }
    static const m3Vec3 outward[6] = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f},  {0.0f, -1.0f, 0.0f},
                                      {0.0f, 1.0f, 0.0f},  {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 1.0f}};
    m.normal = outward[face];
    m.pointCount = 1;
    m.points[0].anchorA = m3Add3(c, m3MulSV3(depth[face], m.normal));
    m.points[0].anchorB = m3Sub3(c, m3MulSV3(radius, m.normal));
    m.points[0].separation = -depth[face] - radius;
    return m;
}

static m3Manifold CollideBounds(const VoxelOther* other, m3Vec3 lo, m3Vec3 hi)
{
    if (other->type == (uint8_t)m3_sphereShape)
    {
        return CollideBallBounds(other->s1, other->radius, lo, hi);
    }
    m3HullData hull;
    m3VoxelBoundsHull(lo, hi, &hull);
    if (other->type == (uint8_t)m3_capsuleShape)
    {
        return m3CollideSegmentHull(&hull, other->s1, other->s2, other->radius);
    }
    return m3CollideHulls(&hull, other->hull, other->q, other->p);
}

// The faces of a chunk where the chunk welded to it does not hold a shape
// back: one bit for each.
static uint32_t OpenFaces(const m3World* world, int32_t slot, int32_t otherShape)
{
    const int32_t* next = &world->voxels.voxelNeighbors[(size_t)slot * 6];
    uint32_t open = 0;
    for (uint32_t face = 0; face < 6; ++face)
    {
        open |= m3VoxelHolder(world, next[face], otherShape) == next[face] ? 0u : 1u << face;
    }
    return open;
}

// How far the solid behind the faces of a box goes for a shape: past the
// border at an open face only into another chunk there that holds it back.
static void CoverOf(const m3World* world, int32_t slot, int32_t box, uint32_t open,
                    int32_t otherShape, uint8_t cover[6])
{
    memcpy(cover, world->voxels.voxelSurface[slot].boxCover[box], 6);
    for (int32_t face = 0; open != 0 && face < 6; ++face)
    {
        if ((open >> face & 1u) != 0)
        {
            int32_t next = world->voxels.voxelNeighbors[(size_t)slot * 6 + (size_t)face];
            next = m3VoxelHolder(world, next, otherShape);
            cover[face] = m3VoxelCoverToward(world, slot, box, face, next);
        }
    }
}

// A box of the surface with its covered faces moved out, along the axes in
// the mask, as far as the solid behind them is whole.
static void StretchBox(const m3World* world, int32_t slot, const VoxelOther* other, int32_t box,
                       int32_t axes, m3Vec3* lo, m3Vec3* hi)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    m3VoxelBoxBounds(&world->voxels.voxelSurface[slot], cell, box, lo, hi);
    uint8_t cover[6];
    CoverOf(world, slot, box, other->open, other->shape, cover);
    if ((axes & 1) != 0)
    {
        lo->x -= (float)cover[0] * cell;
        hi->x += (float)cover[1] * cell;
    }
    if ((axes & 2) != 0)
    {
        lo->y -= (float)cover[2] * cell;
        hi->y += (float)cover[3] * cell;
    }
    if ((axes & 4) != 0)
    {
        lo->z -= (float)cover[4] * cell;
        hi->z += (float)cover[5] * cell;
    }
}

// Whether a place is in a filled cell of a chunk that holds a shape back.
M3_NODISCARD static bool SolidFor(const m3World* world, int32_t slot, m3Vec3 p, int32_t otherShape)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    const int32_t c[3] = {m3CellFromF(floorf(p.x / cell), 2.0e9f),
                          m3CellFromF(floorf(p.y / cell), 2.0e9f),
                          m3CellFromF(floorf(p.z / cell), 2.0e9f)};
    return m3VoxelSolidAround(world, slot, c, otherShape);
}

// Whether a box from lo to hi claims a place that the grid leaves empty.
M3_NODISCARD static bool ClaimsAir(const m3World* world, int32_t slot, int32_t otherShape, m3Vec3 p,
                                   m3Vec3 lo, m3Vec3 hi)
{
    bool within = p.x > lo.x && p.x < hi.x && p.y > lo.y && p.y < hi.y && p.z > lo.z && p.z < hi.z;
    return within && !SolidFor(world, slot, p, otherShape);
}

// Whether a contact lies on the grid's surface: every point has a filled
// cell behind it, and at least one an empty cell in front. Two faces moved
// out claim the corner between them, which neither has looked at, and of a
// face that is covered in part the covered part is inside the solid. A pit
// in that corner shows by what of the body is in it: its middle, or the
// place where it lies deepest in the box.
M3_NODISCARD static bool OnSurface(const m3World* world, int32_t slot, const m3Manifold* m,
                                   const VoxelOther* other, m3Vec3 lo, m3Vec3 hi)
{
    float margin = 0.01f * world->voxels.voxelData[slot].cellSize;
    m3Vec3 in = {margin, margin, margin};
    lo = m3Add3(lo, in);
    hi = m3Sub3(hi, in);
    if (ClaimsAir(world, slot, other->shape, other->middle, lo, hi))
    {
        return false;
    }
    bool open = false;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        m3Vec3 p = m->points[k].anchorA;
        m3Vec3 behind = {m3ClampF(p.x, lo.x, hi.x), m3ClampF(p.y, lo.y, hi.y),
                         m3ClampF(p.z, lo.z, hi.z)};
        if (!SolidFor(world, slot, behind, other->shape) ||
            ClaimsAir(world, slot, other->shape, m->points[k].anchorB, lo, hi))
        {
            return false;
        }
        m3Vec3 before = m3Add3(behind, m3MulSV3(3.0f * margin, m->normal));
        open = open || !SolidFor(world, slot, before, other->shape);
    }
    return open;
}

M3_NODISCARD static bool InOwnGrid(const int32_t cell[3])
{
    return ((cell[0] | cell[1] | cell[2]) & ~(M3_VOXEL_DIM - 1)) == 0;
}

// The sides of a box that a normal leans to: one bit for each face.
static uint32_t LeanSides(m3Vec3 n)
{
    const float lean = 0.001f;
    return (n.x < -lean ? 1u : 0u) | (n.x > lean ? 2u : 0u) | (n.y < -lean ? 4u : 0u) |
           (n.y > lean ? 8u : 0u) | (n.z < -lean ? 16u : 0u) | (n.z > lean ? 32u : 0u);
}

// The sides of a box where the solid goes on beside every point of a contact
// that leans to them, and is no edge there.
static uint32_t SolidSides(const m3World* world, int32_t slot, const m3Manifold* m, m3Vec3 lo,
                           m3Vec3 hi, int32_t otherShape)
{
    float margin = 0.01f * world->voxels.voxelData[slot].cellSize;
    uint32_t sides = LeanSides(m->normal);
    if ((sides & (sides - 1u)) == 0)
    {
        return 0; // straight on one face
    }
    for (int32_t k = 0; k < m->pointCount && sides != 0; ++k)
    {
        m3Vec3 p = m->points[k].anchorA;
        m3Vec3 in = {m3ClampF(p.x, lo.x + margin, hi.x - margin),
                     m3ClampF(p.y, lo.y + margin, hi.y - margin),
                     m3ClampF(p.z, lo.z + margin, hi.z - margin)};
        const m3Vec3 beside[6] = {{lo.x - margin, in.y, in.z}, {hi.x + margin, in.y, in.z},
                                  {in.x, lo.y - margin, in.z}, {in.x, hi.y + margin, in.z},
                                  {in.x, in.y, lo.z - margin}, {in.x, in.y, hi.z + margin}};
        const float past[6] = {in.x - p.x, p.x - in.x, in.y - p.y,
                               p.y - in.y, in.z - p.z, p.z - in.z};
        for (uint32_t face = 0; face < 6; ++face)
        {
            bool solid = (sides >> face & 1u) != 0 && past[face] > 0.0f &&
                         SolidFor(world, slot, beside[face], otherShape);
            sides &= solid ? ~0u : ~(1u << face);
        }
    }
    return sides;
}

// The point of a ball's or capsule's core, or of a hull, that lies lowest
// where a side of a box faces up.
static m3Vec3 LowestTo(const VoxelOther* other, uint32_t side)
{
    m3Vec3 up = {side == 1u ? -1.0f : (side == 2u ? 1.0f : 0.0f),
                 side == 4u ? -1.0f : (side == 8u ? 1.0f : 0.0f),
                 side == 16u ? -1.0f : (side == 32u ? 1.0f : 0.0f)};
    if (other->hull == NULL)
    {
        bool second = other->type == (uint8_t)m3_capsuleShape &&
                      m3Dot3(up, other->s2) < m3Dot3(up, other->s1);
        return second ? other->s2 : other->s1;
    }
    m3Vec3 lowest = {0.0f, 0.0f, 0.0f};
    float least = 3.4e38f;
    for (int32_t v = 0; v < other->hull->vertexCount; ++v)
    {
        m3Vec3 p = m3Add3(m3RotateVec3(other->q, other->hull->vertices[v]), other->p);
        lowest = m3Dot3(up, p) < least ? p : lowest;
        least = m3MinF(least, m3Dot3(up, p));
    }
    return lowest;
}

// How far a side of a box moves to be below a place that is out by a way.
static float WholeCells(float out, float cell)
{
    return cell * (1.0f + floorf(m3MaxF(out, 0.0f) / cell));
}

// Whether every point of a contact is on a chunk that collides with a shape.
M3_NODISCARD static bool OnSolidFor(const m3World* world, int32_t slot, const m3Manifold* m,
                                    int32_t otherShape)
{
    float margin = 0.01f * world->voxels.voxelData[slot].cellSize;
    bool solid = m->pointCount > 0;
    for (int32_t k = 0; k < m->pointCount && solid; ++k)
    {
        m3Vec3 behind = m3Sub3(m->points[k].anchorA, m3MulSV3(margin, m->normal));
        solid = SolidFor(world, slot, behind, otherShape);
    }
    return solid;
}

// Moves sides of a box out by ways of whole cells, one for each axis. False
// when one of them is past the body already.
M3_NODISCARD static bool MoveOut(const VoxelOther* other, uint32_t sides, m3Vec3 by, m3Vec3* lo,
                                 m3Vec3* hi)
{
    bool past =
        ((sides & 1u) != 0 && lo->x < other->lo.x) || ((sides & 2u) != 0 && hi->x > other->hi.x) ||
        ((sides & 4u) != 0 && lo->y < other->lo.y) || ((sides & 8u) != 0 && hi->y > other->hi.y) ||
        ((sides & 16u) != 0 && lo->z < other->lo.z) || ((sides & 32u) != 0 && hi->z > other->hi.z);
    lo->x -= (sides & 1u) != 0 ? by.x : 0.0f;
    hi->x += (sides & 2u) != 0 ? by.x : 0.0f;
    lo->y -= (sides & 4u) != 0 ? by.y : 0.0f;
    hi->y += (sides & 8u) != 0 ? by.y : 0.0f;
    lo->z -= (sides & 16u) != 0 ? by.z : 0.0f;
    hi->z += (sides & 32u) != 0 ? by.z : 0.0f;
    return !past;
}

// The way that takes a box to below the lowest place of a body whose contact
// leans over solid at sides: such a place is beside the box as a rule, over
// the same level, and up to a hundred cells away under a wide body. Up is
// where the normal n points most.
static m3Vec3 WayBelow(const VoxelOther* other, m3Vec3 n, uint32_t sides, float cell, m3Vec3 lo,
                       m3Vec3 hi)
{
    m3Vec3 size = {m3AbsF(n.x), m3AbsF(n.y), m3AbsF(n.z)};
    uint32_t axis = size.y >= size.x && size.y >= size.z ? 12u : (size.x >= size.z ? 3u : 48u);
    m3Vec3 at = LowestTo(other, LeanSides(n) & axis);
    return (m3Vec3){WholeCells((sides & 1u) != 0 ? lo.x - at.x : at.x - hi.x, cell),
                    WholeCells((sides & 4u) != 0 ? lo.y - at.y : at.y - hi.y, cell),
                    WholeCells((sides & 16u) != 0 ? lo.z - at.z : at.z - hi.z, cell)};
}

// How far the solid goes on from a place in a box, by a step of one cell, and
// no farther than the body is wide.
static float SolidRow(const m3World* world, int32_t slot, int32_t otherShape, m3Vec3 from,
                      m3Vec3 step, float width)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    float way = 0.0f;
    m3Vec3 at = m3Add3(from, step);
    while (way <= width && SolidFor(world, slot, at, otherShape))
    {
        way += cell;
        at = m3Add3(at, step);
    }
    return m3MaxF(way, cell);
}

// The way that takes a box to where the solid beside its contact ends: a true
// edge is there, and a body whose lowest place is past it leans on that.
static m3Vec3 WayToEdge(const m3World* world, int32_t slot, const VoxelOther* other,
                        const m3Manifold* m, uint32_t sides, m3Vec3 lo, m3Vec3 hi)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    float margin = 0.01f * cell;
    m3Vec3 p = m->points[0].anchorA;
    m3Vec3 in = {m3ClampF(p.x, lo.x + margin, hi.x - margin),
                 m3ClampF(p.y, lo.y + margin, hi.y - margin),
                 m3ClampF(p.z, lo.z + margin, hi.z - margin)};
    m3Vec3 wide = m3Sub3(other->hi, other->lo);
    m3Vec3 x = {(sides & 1u) != 0 ? -cell : cell, 0.0f, 0.0f};
    m3Vec3 y = {0.0f, (sides & 4u) != 0 ? -cell : cell, 0.0f};
    m3Vec3 z = {0.0f, 0.0f, (sides & 16u) != 0 ? -cell : cell};
    return (m3Vec3){(sides & 3u) != 0 ? SolidRow(world, slot, other->shape, in, x, wide.x) : cell,
                    (sides & 12u) != 0 ? SolidRow(world, slot, other->shape, in, y, wide.y) : cell,
                    (sides & 48u) != 0 ? SolidRow(world, slot, other->shape, in, z, wide.z) : cell};
}

// What a contact that leans over an edge becomes where the solid goes on
// beside the edge: the box is moved out over there until its contact leans
// over no such edge. That is where the body's lowest place is over the box or
// the solid ends, so the way is no longer than the body is wide. The box is
// moved to below that place at once, else to where the solid ends, and by one
// cell where neither gives a contact on solid. Where one cell gives none on
// the grid's surface the first contact stays, as the body may have no other.
static m3Manifold StraightContact(const m3World* world, int32_t slot, const VoxelOther* other,
                                  const m3Manifold* m, m3Vec3 lo, m3Vec3 hi)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    m3Manifold straight = *m;
    uint32_t sides = SolidSides(world, slot, m, lo, hi, other->shape);
    int32_t tries = 0; // below, to the edge, by one cell
    while (sides != 0)
    {
        m3Vec3 way = {cell, cell, cell};
        if (tries == 0)
        {
            way = WayBelow(other, straight.normal, sides, cell, lo, hi);
        }
        else if (tries == 1)
        {
            way = WayToEdge(world, slot, other, &straight, sides, lo, hi);
        }
        m3Vec3 farLo = lo;
        m3Vec3 farHi = hi;
        if (!MoveOut(other, sides, way, &farLo, &farHi))
        {
            return *m;
        }
        m3Manifold moved = CollideBounds(other, farLo, farHi);
        if (moved.pointCount > 0 && OnSurface(world, slot, &moved, other, farLo, farHi) &&
            (tries == 2 || OnSolidFor(world, slot, &moved, other->shape)))
        {
            straight = moved;
            lo = farLo;
            hi = farHi;
            // The place below stays where it is while the body leans to the
            // same sides, and what was refused is not asked again.
            uint32_t next = SolidSides(world, slot, &straight, lo, hi, other->shape);
            tries = next != sides ? 0 : (tries == 0 ? 1 : tries);
            sides = next;
        }
        else if (tries == 2)
        {
            return *m;
        }
        else
        {
            tries += 1;
        }
    }
    return straight;
}

static float DeepestOf(const m3Manifold* m)
{
    float deepest = 3.4e38f;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        deepest = m3MinF(deepest, m->points[k].separation);
    }
    return deepest;
}

// One box of the surface against the other shape. Seam welding: a covered
// face is interior geometry. Moving it outward as far as the solid behind it
// is whole lets the kernels answer with what lies beyond it. Where the
// contact is not on the grid's surface then, the box is moved out along
// fewer axes, and along one alone everything it claims is filled.
static m3Manifold CollideVoxelBox(const m3World* world, int32_t slot, const VoxelOther* other,
                                  int32_t box)
{
    static const uint8_t axes[3][3] = {{7, 7, 7}, {6, 5, 3}, {4, 2, 1}};
    m3Manifold best;
    memset(&best, 0, sizeof(best));
    bool off = true;
    for (int32_t fewer = 0; fewer < 3 && off && best.pointCount == 0; ++fewer)
    {
        off = false;
        for (int32_t k = 0; k < (fewer == 0 ? 1 : 3); ++k)
        {
            m3Vec3 lo;
            m3Vec3 hi;
            StretchBox(world, slot, other, box, axes[fewer][k], &lo, &hi);
            m3Manifold m = CollideBounds(other, lo, hi);
            if (m.pointCount == 0)
            {
                continue;
            }
            if (!OnSurface(world, slot, &m, other, lo, hi))
            {
                off = true;
            }
            else if (DeepestOf(&m) < DeepestOf(&best))
            {
                m = StraightContact(world, slot, other, &m, lo, hi);
                best = DeepestOf(&m) < DeepestOf(&best) ? m : best;
            }
        }
    }
    return best;
}

// One box of the surface as it is, for a sensor, which asks whether it
// touches the solid and not how the solid pushes.
static m3Manifold TouchVoxelBox(const m3World* world, int32_t slot, const VoxelOther* other,
                                int32_t box)
{
    m3Vec3 lo;
    m3Vec3 hi;
    m3VoxelBoxBounds(&world->voxels.voxelSurface[slot], world->voxels.voxelData[slot].cellSize, box,
                     &lo, &hi);
    return CollideBounds(other, lo, hi);
}

// The cells a coordinate can be in, the upper one first: two when it is on
// the border to a welded chunk, give or take a rounding, else one. Each
// chunk rounds the coordinate in its own frame. The band around the border
// begins a little earlier for the chunk above it, so where the two do not
// agree both have the body, and it is never left to the other by both.
static int32_t CellsAt(float at, float cell, int32_t below, int32_t above, int32_t out[2])
{
    float extent = (float)M3_VOXEL_DIM * cell;
    float band = 0.001f * cell;
    if (below >= 0 && at >= -2.0f * band && at <= band)
    {
        out[0] = 0;
        out[1] = -1;
        return 2;
    }
    if (above >= 0 && at >= extent - band && at <= extent + 2.0f * band)
    {
        out[0] = M3_VOXEL_DIM;
        out[1] = M3_VOXEL_DIM - 1;
        return 2;
    }
    out[0] = m3CellFromF(floorf(at / cell), 2.0e9f);
    return 1;
}

// The filled cell that holds a body's center, counted from a chunk's own
// grid. On a border it is the first filled one of those around it, in an
// order that is the same from every chunk there, so one of them has it.
// False where the center is in no filled cell.
M3_NODISCARD static bool CellOfCenter(const m3World* world, int32_t slot, int32_t otherShape,
                                      m3Vec3 center, int32_t out[3])
{
    float cell = world->voxels.voxelData[slot].cellSize;
    const int32_t* next = &world->voxels.voxelNeighbors[(size_t)slot * 6];
    int32_t x[2];
    int32_t y[2];
    int32_t z[2];
    int32_t countX = CellsAt(center.x, cell, next[0], next[1], x);
    int32_t countY = CellsAt(center.y, cell, next[2], next[3], y);
    int32_t countZ = CellsAt(center.z, cell, next[4], next[5], z);
    for (int32_t i = 0; i < countX * countY * countZ; ++i)
    {
        const int32_t c[3] = {x[i % countX], y[i / countX % countY], z[i / countX / countY]};
        if (m3VoxelSolidAround(world, slot, c, otherShape))
        {
            memcpy(out, c, sizeof(c));
            return true;
        }
    }
    return false;
}

// A point moved into a cell it is on the border of.
static m3Vec3 IntoCell(m3Vec3 p, const int32_t at[3], float cell)
{
    float in = 0.001f * cell;
    return (m3Vec3){m3ClampF(p.x, (float)at[0] * cell, (float)(at[0] + 1) * cell - in),
                    m3ClampF(p.y, (float)at[1] * cell, (float)(at[1] + 1) * cell - in),
                    m3ClampF(p.z, (float)at[2] * cell, (float)(at[2] + 1) * cell - in)};
}

// How far a shape reaches from its center against a direction: what has to
// follow the center out for the shape to be free.
static float ReachBehind(const VoxelOther* other, m3Vec3 center, m3Vec3 n)
{
    if (other->hull == NULL)
    {
        bool ball = other->type == (uint8_t)m3_sphereShape;
        m3Vec3 half = m3MulSV3(ball ? 0.0f : 0.5f, m3Sub3(other->s2, other->s1));
        return other->radius + m3AbsF(m3Dot3(half, n));
    }
    float reach = 0.0f;
    for (int32_t v = 0; v < other->hull->vertexCount; ++v)
    {
        m3Vec3 p = m3Add3(m3RotateVec3(other->q, other->hull->vertices[v]), other->p);
        reach = m3MaxF(reach, m3Dot3(m3Sub3(center, p), n));
    }
    return reach;
}

enum
{
    MAX_LISTED = 16, // contacts of boxes held; what is past them is asked twice
    WAYS = 8,        // an eighth of a turn apart: they find every corner of a patch
    MAX_PATCH = WAYS + M3_MANIFOLD_MAX_POINTS
};

// The points furthest out in fixed ways across a normal, which are the
// corners of the patch they span.
typedef struct Corners
{
    m3ManifoldPoint point[WAYS];
    float out[WAYS];
    bool found[WAYS];
} Corners;

// What holds a body on the boxes that push the way the deepest contact does.
// A point that is about as deep as the deepest carries. One above that hovers
// and only stops a body that tilts, so it never takes the place of one that
// carries.
typedef struct Patch
{
    m3Manifold lead; // the deepest contact
    m3Vec3 t1;
    m3Vec3 t2;
    float carries; // up to this separation
    float same;    // two points no further apart are one
    bool more;     // than the lead has
    Corners carrying;
    Corners hovering;
} Patch;

static void BeginPatch(Patch* patch, const m3Manifold* lead, float cell)
{
    memset(patch, 0, sizeof(*patch));
    patch->lead = *lead;
    m3MakeTangentBasis(lead->normal, &patch->t1, &patch->t2);
    // A step of the ground is a cell high: the floor below one never carries.
    patch->carries = DeepestOf(lead) + m3MinF(0.25f * M3_SPECULATIVE_DISTANCE, 0.25f * cell);
    patch->same = 0.02f * cell;
}

M3_NODISCARD static bool HasPlace(const m3ManifoldPoint* points, int32_t count,
                                  const m3ManifoldPoint* p, float same)
{
    bool has = false;
    for (int32_t i = 0; i < count && !has; ++i)
    {
        m3Vec3 d = m3Sub3(points[i].anchorA, p->anchorA);
        has = m3Dot3(d, d) < same * same;
    }
    return has;
}

// Takes a point in where it is further out than the one there, by more than
// two that are one can be: the first of those stays, and its push with it.
static void OfferCorner(Patch* patch, const m3ManifoldPoint* p)
{
    Corners* corners = p->separation <= patch->carries ? &patch->carrying : &patch->hovering;
    float x = m3Dot3(p->anchorA, patch->t1);
    float y = m3Dot3(p->anchorA, patch->t2);
    float a = 0.707106781f * (x + y);
    float b = 0.707106781f * (x - y);
    const float out[WAYS] = {x, a, y, -b, -x, -a, -y, b};
    for (int32_t k = 0; k < WAYS; ++k)
    {
        if (!corners->found[k] || out[k] > corners->out[k] + patch->same)
        {
            corners->found[k] = true;
            corners->out[k] = out[k];
            corners->point[k] = *p;
        }
    }
}

// Adds a contact that pushes the way the lead does, but for its points where
// the lead has one: boxes that go on below the same floor each answer with
// the whole of it.
static void AddToPatch(Patch* patch, const m3Manifold* m)
{
    if (m->pointCount == 0 || m3Dot3(m->normal, patch->lead.normal) < 0.99f)
    {
        return;
    }
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        if (!HasPlace(patch->lead.points, patch->lead.pointCount, &m->points[k], patch->same))
        {
            patch->more = true;
            OfferCorner(patch, &m->points[k]);
        }
    }
}

// The corners of the patch and the lead's own points, each place once: those
// that carry or those that hover.
static int32_t ListPoints(const Patch* patch, bool carrying, m3ManifoldPoint out[MAX_PATCH])
{
    int32_t count = 0;
    for (int32_t k = 0; k < patch->lead.pointCount; ++k)
    {
        if ((patch->lead.points[k].separation <= patch->carries) == carrying)
        {
            out[count++] = patch->lead.points[k];
        }
    }
    const Corners* corners = carrying ? &patch->carrying : &patch->hovering;
    for (int32_t k = 0; k < WAYS; ++k)
    {
        if (corners->found[k] && !HasPlace(out, count, &corners->point[k], patch->same))
        {
            out[count++] = corners->point[k];
        }
    }
    return count;
}

// The listed point that is furthest from all a contact has, or -1.
static int32_t FurthestFrom(const m3Manifold* m, const m3ManifoldPoint* points, int32_t count)
{
    int32_t furthest = -1;
    float way = 0.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        float nearest = 3.4e38f;
        for (int32_t k = 0; k < m->pointCount; ++k)
        {
            m3Vec3 d = m3Sub3(points[i].anchorA, m->points[k].anchorA);
            nearest = m3MinF(nearest, m3Dot3(d, d));
        }
        furthest = nearest > way ? i : furthest;
        way = m3MaxF(way, nearest);
    }
    return furthest;
}

// Two points of one contact never share an id, or both would start from the
// push of one.
static void TellApart(m3Manifold* m)
{
    for (int32_t k = 1; k < m->pointCount; ++k)
    {
        for (int32_t i = 0; i < k; ++i)
        {
            if (m->points[i].id == m->points[k].id)
            {
                m->points[k].id = (uint16_t)(m->points[k].id + 1u);
                i = -1;
            }
        }
    }
}

// One contact of a patch: four of the points that carry, spread out, and
// where there are fewer, those that hover furthest from them. A body that
// lies on several boxes is held on all of them at once and does not rock
// from one to the next.
static m3Manifold ContactOf(const Patch* patch)
{
    m3Manifold m = patch->lead;
    if (!patch->more)
    {
        return m;
    }
    m3ManifoldPoint points[MAX_PATCH];
    m3Vec3 at[MAX_PATCH];
    float separation[MAX_PATCH];
    int32_t count = ListPoints(patch, true, points);
    for (int32_t i = 0; i < count; ++i)
    {
        at[i] = points[i].anchorA;
        separation[i] = points[i].separation;
    }
    int32_t kept[M3_MANIFOLD_MAX_POINTS];
    m.pointCount = m3ReduceContactPoints(at, separation, count, m.normal, kept);
    for (int32_t k = 0; k < m.pointCount; ++k)
    {
        m.points[k] = points[kept[k]];
    }
    count = ListPoints(patch, false, points);
    int32_t next = FurthestFrom(&m, points, count);
    while (m.pointCount < M3_MANIFOLD_MAX_POINTS && next >= 0)
    {
        m.points[m.pointCount++] = points[next];
        next = FurthestFrom(&m, points, count);
    }
    TellApart(&m);
    return m;
}

static m3Manifold CollideBox(const m3World* world, int32_t slot, const VoxelOther* other,
                             int32_t box, bool sensor)
{
    m3Manifold m =
        sensor ? TouchVoxelBox(world, slot, other, box) : CollideVoxelBox(world, slot, other, box);
    // Mix the box index into the feature ids so a warm start follows its
    // box, never a neighbor's.
    for (int32_t k = 0; k < m.pointCount; ++k)
    {
        m.points[k].id = (uint16_t)(m.points[k].id ^ (uint16_t)(box * 0x9E3u));
    }
    return m;
}

// The contacts of a chunk's boxes with one shape.
typedef struct BoxContacts
{
    m3Manifold lead;               // the deepest, the lowest box's on ties
    m3Manifold listed[MAX_LISTED]; // the first ones, in ascending box order
    int32_t count;
    int32_t past; // the first box that found the list full, or -1
} BoxContacts;

static void ListContacts(const m3World* world, int32_t slot, const VoxelOther* other,
                         const m3MeshBvhHits* gather, bool sensor, BoxContacts* list)
{
    memset(&list->lead, 0, sizeof(list->lead));
    list->count = 0;
    list->past = -1;
    for (int32_t box = m3MeshBvhFirstHit(gather); box >= 0; box = m3MeshBvhNextHit(gather, box))
    {
        m3Manifold m = CollideBox(world, slot, other, box, sensor);
        if (m.pointCount == 0)
        {
            continue;
        }
        if (DeepestOf(&m) < DeepestOf(&list->lead))
        {
            list->lead = m;
        }
        if (list->count < MAX_LISTED)
        {
            list->listed[list->count++] = m;
        }
        else if (list->past < 0)
        {
            list->past = box;
        }
    }
}

// The contact of a chunk's surface with a shape: the deepest of all boxes
// says which way it pushes, and then every box that pushes that way gives its
// points. So no number of boxes and no order of them decides who holds.
static m3Manifold CollideSurface(const m3World* world, int32_t slot, const VoxelOther* other,
                                 bool sensor)
{
    m3MeshBvhHits gather;
    m3MeshBvhGather(&world->voxels.voxelSurface[slot].bvh, other->lo, other->hi, &gather);
    BoxContacts list;
    ListContacts(world, slot, other, &gather, sensor, &list);
    if (list.count < 2 || sensor)
    {
        return list.lead;
    }
    Patch patch;
    BeginPatch(&patch, &list.lead, world->voxels.voxelData[slot].cellSize);
    for (int32_t i = 0; i < list.count; ++i)
    {
        AddToPatch(&patch, &list.listed[i]);
    }
    for (int32_t box = list.past; box >= 0; box = m3MeshBvhNextHit(&gather, box))
    {
        m3Manifold m = CollideBox(world, slot, other, box, false);
        AddToPatch(&patch, &m);
    }
    return ContactOf(&patch);
}

// Voxel chunk versus convex: the surface BVH gathers merged boxes in
// ascending order; each candidate runs the family's exact kernel in the
// CHUNK frame (boxes are axis-aligned there by construction, so the sphere
// case is an exact clamp); the deepest candidate names the direction (ties to
// the lower box index via the ascending scan), and the points of all that
// push that way make the manifold. Feature ids mix the box index so warm
// starts follow their box across rebuilds.
void m3CollideVoxelConvex(m3World* world, m3Manifold* fresh, int32_t voxelShape, int32_t otherShape,
                          int voxelIsA)
{
    int32_t slot = world->shapes.shapeVoxelIndex[voxelShape];
    const m3VoxelChunkData* chunk = &world->voxels.voxelData[slot];
    float cell = chunk->cellSize;
    int32_t voxelBody = world->shapes.shapeBody[voxelShape];
    int32_t otherBody = world->shapes.shapeBody[otherShape];
    m3Transform xfVv = m3ShapeWorldTransform(world, voxelShape);
    m3Transform xfOv = m3ShapeWorldTransform(world, otherShape);
    const m3Transform* xfV = &xfVv;
    const m3Transform* xfO = &xfOv;
    uint8_t otherType = world->shapes.shapeType[otherShape];

    m3Quat conjV = {-xfV->q.x, -xfV->q.y, -xfV->q.z, xfV->q.w};
    m3Quat qRel = m3MulQuat(conjV, xfO->q);
    m3Vec3 dp = {(float)(xfO->p.x - xfV->p.x), (float)(xfO->p.y - xfV->p.y),
                 (float)(xfO->p.z - xfV->p.z)};
    m3Vec3 pRel = m3InvRotateVec3(xfV->q, dp);

    float radius = world->shapes.shapeGeom[otherShape].s;
    m3Vec3 s1 = {0.0f, 0.0f, 0.0f};
    m3Vec3 s2 = {0.0f, 0.0f, 0.0f};
    m3Vec3 boundLo;
    m3Vec3 boundHi;
    const m3HullData* otherHull = NULL;
    if (otherType == (uint8_t)m3_hullShape)
    {
        otherHull = &world->hulls.hullData[world->shapes.shapeHullIndex[otherShape]];
        boundLo = (m3Vec3){3.4e38f, 3.4e38f, 3.4e38f};
        boundHi = (m3Vec3){-3.4e38f, -3.4e38f, -3.4e38f};
        for (int32_t v = 0; v < otherHull->vertexCount; ++v)
        {
            m3Vec3 p = m3Add3(m3RotateVec3(qRel, otherHull->vertices[v]), pRel);
            boundLo.x = m3MinF(boundLo.x, p.x);
            boundLo.y = m3MinF(boundLo.y, p.y);
            boundLo.z = m3MinF(boundLo.z, p.z);
            boundHi.x = m3MaxF(boundHi.x, p.x);
            boundHi.y = m3MaxF(boundHi.y, p.y);
            boundHi.z = m3MaxF(boundHi.z, p.z);
        }
        radius = 0.0f;
    }
    else if (otherType == (uint8_t)m3_sphereShape)
    {
        s1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        boundLo = s1;
        boundHi = s1;
    }
    else
    {
        s1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        s2 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v2), pRel);
        boundLo.x = m3MinF(s1.x, s2.x);
        boundLo.y = m3MinF(s1.y, s2.y);
        boundLo.z = m3MinF(s1.z, s2.z);
        boundHi.x = m3MaxF(s1.x, s2.x);
        boundHi.y = m3MaxF(s1.y, s2.y);
        boundHi.z = m3MaxF(s1.z, s2.z);
    }
    float reach = radius + M3_SPECULATIVE_DISTANCE;
    m3Vec3 middle =
        otherHull != NULL
            ? m3Add3(m3RotateVec3(qRel, otherHull->center), pRel)
            : m3MulSV3(0.5f, m3Add3(s1, otherType == (uint8_t)m3_sphereShape ? s1 : s2));
    m3Vec3 qlo = {boundLo.x - reach, boundLo.y - reach, boundLo.z - reach};
    m3Vec3 qhi = {boundHi.x + reach, boundHi.y + reach, boundHi.z + reach};
    uint32_t open = OpenFaces(world, slot, otherShape);
    VoxelOther other = {otherType, radius, s1,  s2,  otherHull,  qRel,
                        pRel,      middle, qlo, qhi, otherShape, open};

    // A sensor overlaps what it overlaps: nothing pushes it.
    bool sensor = world->shapes.shapeSensor[otherShape] != 0;

    // Interior depenetration: when the OTHER shape's center
    // is inside the solid, the surface candidates are meaningless
    // (every nearby face is interior). A grid BFS names the nearest
    // exposed face; one synthetic contact walks the body out at a
    // depth clamped to two cells per step, so the soft solver's
    // pushout stays gentle by construction: recovery, never launch.
    {
        m3Vec3 center;
        if (otherType == (uint8_t)m3_hullShape)
        {
            center = m3Add3(m3RotateVec3(qRel, otherHull->unitCom), pRel);
        }
        else if (otherType == (uint8_t)m3_sphereShape)
        {
            center = s1;
        }
        else
        {
            center = m3MulSV3(0.5f, m3Add3(s1, s2));
        }
        int32_t at[3];
        bool held = !sensor && CellOfCenter(world, slot, otherShape, center, at);
        if (held && !InOwnGrid(at))
        {
            return; // the chunk there pushes it out, this one would push back
        }
        center = held ? IntoCell(center, at, cell) : center;
        m3Vec3 escapeNormal;
        float depth; // from the center to the exit
        if (held && m3VoxelEscape(world, slot, otherShape, center, &escapeNormal, &depth))
        {
            depth = m3MinF(depth, 2.0f * cell);
            m3Manifold escape;
            memset(&escape, 0, sizeof(escape));
            escape.normal = escapeNormal;
            escape.pointCount = 1;
            escape.points[0].anchorA = m3Add3(center, m3MulSV3(depth, escapeNormal));
            escape.points[0].anchorB = center;
            escape.points[0].separation = -(depth + ReachBehind(&other, center, escapeNormal));
            escape.points[0].id = 0x7FFE; // the reserved escape feature
            fresh->normal = m3RotateVec3(xfV->q, escape.normal);
            fresh->pointCount = 1;
            m3Vec3 rA = m3RotateVec3(xfV->q, escape.points[0].anchorA);
            m3Vec3 rB = m3RotateVec3(xfV->q, escape.points[0].anchorB);
            fresh->points[0] = escape.points[0];
            fresh->points[0].anchorA =
                m3AnchorFromCom(world, voxelBody, xfV->p.x + (double)rA.x, xfV->p.y + (double)rA.y,
                                xfV->p.z + (double)rA.z);
            fresh->points[0].anchorB =
                m3AnchorFromCom(world, otherBody, xfV->p.x + (double)rB.x, xfV->p.y + (double)rB.y,
                                xfV->p.z + (double)rB.z);
            if (!voxelIsA)
            {
                fresh->normal = m3Neg3(fresh->normal);
                m3Vec3 tmp = fresh->points[0].anchorA;
                fresh->points[0].anchorA = fresh->points[0].anchorB;
                fresh->points[0].anchorB = tmp;
            }
            return;
        }
    }

    m3Manifold best = CollideSurface(world, slot, &other, sensor);
    if (best.pointCount == 0)
    {
        return;
    }
    // Rebase from the chunk frame to world COM anchors (the hull-hull
    // convention: anchors arrive as chunk-frame positions).
    fresh->normal = m3RotateVec3(xfV->q, best.normal);
    fresh->pointCount = best.pointCount;
    for (int32_t k = 0; k < best.pointCount; ++k)
    {
        m3Vec3 rA = m3RotateVec3(xfV->q, best.points[k].anchorA);
        m3Vec3 rB = m3RotateVec3(xfV->q, best.points[k].anchorB);
        fresh->points[k] = best.points[k];
        fresh->points[k].anchorA =
            m3AnchorFromCom(world, voxelBody, xfV->p.x + (double)rA.x, xfV->p.y + (double)rA.y,
                            xfV->p.z + (double)rA.z);
        fresh->points[k].anchorB =
            m3AnchorFromCom(world, otherBody, xfV->p.x + (double)rB.x, xfV->p.y + (double)rB.y,
                            xfV->p.z + (double)rB.z);
    }
    if (!voxelIsA)
    {
        fresh->normal = m3Neg3(fresh->normal);
        for (int32_t k = 0; k < fresh->pointCount; ++k)
        {
            m3Vec3 tmp = fresh->points[k].anchorA;
            fresh->points[k].anchorA = fresh->points[k].anchorB;
            fresh->points[k].anchorB = tmp;
        }
    }
}
