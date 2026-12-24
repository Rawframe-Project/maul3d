// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A patch of voxel contacts (voxel_patch.h).

#include "voxel_patch.h"

#include "further.h"
#include "manifold.h"

#include <string.h>

enum
{
    MAX_PATCH = M3_PATCH_WAYS + M3_MANIFOLD_MAX_POINTS
};

void m3BeginVoxelPatch(m3VoxelPatch* patch, const m3Manifold* lead, float cell)
{
    memset(patch, 0, sizeof(*patch));
    patch->lead = *lead;
    m3MakeTangentBasis(lead->normal, &patch->t1, &patch->t2);
    // A step of the ground is a cell high: the floor below one never carries.
    patch->carries =
        m3DeepestSeparation(lead) + m3MinF(0.25f * M3_SPECULATIVE_DISTANCE, 0.25f * cell);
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
static void OfferCorner(m3VoxelPatch* patch, const m3ManifoldPoint* p)
{
    m3PatchCorners* corners = p->separation <= patch->carries ? &patch->carrying : &patch->hovering;
    float x = m3Dot3(p->anchorA, patch->t1);
    float y = m3Dot3(p->anchorA, patch->t2);
    float a = 0.707106781f * (x + y);
    float b = 0.707106781f * (x - y);
    const float out[M3_PATCH_WAYS] = {x, a, y, -b, -x, -a, -y, b};
    for (int32_t k = 0; k < M3_PATCH_WAYS; ++k)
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
void m3AddToVoxelPatch(m3VoxelPatch* patch, const m3Manifold* m)
{
    if (m->pointCount == 0 || m3Dot3(m->normal, patch->lead.normal) < M3_ONE_WAY)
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
static int32_t ListPoints(const m3VoxelPatch* patch, bool carrying, m3ManifoldPoint out[MAX_PATCH])
{
    int32_t count = 0;
    for (int32_t k = 0; k < patch->lead.pointCount; ++k)
    {
        if ((patch->lead.points[k].separation <= patch->carries) == carrying)
        {
            out[count++] = patch->lead.points[k];
        }
    }
    const m3PatchCorners* corners = carrying ? &patch->carrying : &patch->hovering;
    for (int32_t k = 0; k < M3_PATCH_WAYS; ++k)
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
m3Manifold m3ContactOfVoxelPatch(const m3VoxelPatch* patch)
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
