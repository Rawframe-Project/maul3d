// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box3D)
// Dirk Gregorius contributed portions of Box3D's code
//
// A ray against a convex hull, and what it passes of it by no more than rounding (ray_seam.c).
//
// Altered from Box3D's hull.c.
// Theirs: the steps against a hull, face by face.
// Ours: what passes by a hair, and front faces only.
// Their license is in LICENSES/MIT-box3d.txt.

#include "ray_hull.h"

#include "world_internal.h"

#include <float.h>

static float HullExtent(const m3HullData* hull)
{
    float extent = 0.0f;
    for (int32_t v = 0; v < hull->vertexCount; ++v)
    {
        m3Vec3 p = hull->vertices[v];
        extent = m3MaxF(extent, m3MaxF(m3AbsF(p.x), m3MaxF(m3AbsF(p.y), m3AbsF(p.z))));
    }
    return extent;
}

// How a ray crosses a hull, or one wider by the slack.
typedef struct HullCrossing
{
    float enter; // fractions along the ray
    float leave;
    float before;    // where it came to the face before the last, 0 if there is none
    float begins;    // how far in front of the nearest face, less than 0 inside
    int32_t enterBy; // faces, -1 while there is none
    int32_t leaveBy;
} HullCrossing;

static void EnterBy(HullCrossing* cross, float t, int32_t face)
{
    if (t > cross->enter)
    {
        cross->before = cross->enter;
        cross->enter = t;
        cross->enterBy = face;
    }
    else if (t > cross->before)
    {
        cross->before = t;
    }
}

static void LeaveBy(HullCrossing* cross, float t, int32_t face)
{
    if (t < cross->leave)
    {
        cross->leave = t;
        cross->leaveBy = face;
    }
}

// Whether a ray that leaves one face before it comes to another is ever within the slack of
// both planes. It is nearest to their edge in between.
M3_NODISCARD static bool IsByTheEdge(m3Vec3 d, const m3HullData* hull, float slack,
                                     HullCrossing cross)
{
    float in = cross.enterBy < 0 ? 0.0f : -m3Dot3(hull->faceNormals[cross.enterBy], d);
    float out = cross.leaveBy < 0 ? 0.0f : m3Dot3(hull->faceNormals[cross.leaveBy], d);
    if (cross.enterBy < 0 || cross.leaveBy < 0)
    {
        // It begins past the one, or ends before the other.
        return (cross.enter - cross.leave) * (in + out) <= slack;
    }
    return (cross.enter - cross.leave) * in * out <= slack * (in + out);
}

// Where a ray meets a plane. One that runs along it is past it from the start, or in front of it
// to the end.
static float MeetsAt(float dist, float denom)
{
    if (denom != 0.0f)
    {
        return -dist / denom;
    }
    return dist > 0.0f ? -1.0f : 1.0f;
}

// Clips the ray against every face plane (a front-facing one is entered by, a back-facing one
// left by); classic slab logic. False when it passes the hull by more than the slack.
M3_NODISCARD static bool CrossHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float slack,
                                   HullCrossing* own)
{
    float enter = 0.0f;
    float leave = 1.0f;
    float before = 0.0f;
    float begins = -FLT_MAX;
    int32_t enterBy = -1;
    int32_t leaveBy = -1;
    int32_t count = hull->faceCount;
    for (int32_t f = 0; f < count; ++f)
    {
        m3Vec3 n = hull->faceNormals[f];
        float dist = m3Dot3(n, o) - hull->faceOffsets[f];
        float denom = m3Dot3(n, d);
        begins = m3MaxF(begins, dist);
        if (denom == 0.0f && dist > slack)
        {
            return false; // parallel and outside this face
        }
        float t = MeetsAt(dist, denom);
        if (denom < 0.0f)
        {
            before = m3MaxF(before, m3MinF(t, enter));
            enterBy = t > enter ? f : enterBy;
            enter = m3MaxF(t, enter);
        }
        else if (t < leave)
        {
            leave = t;
            leaveBy = f;
        }
        if (enter > leave &&
            !IsByTheEdge(d, hull, slack,
                         (HullCrossing){enter, leave, before, begins, enterBy, leaveBy}))
        {
            return false;
        }
    }
    *own = (HullCrossing){enter, leave, before, begins, enterBy, leaveBy};
    return true;
}

// The same for a hull wider by the slack.
M3_NODISCARD static bool CrossWide(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float slack,
                                   HullCrossing* wide)
{
    *wide = (HullCrossing){0.0f, 1.0f, 0.0f, 0.0f, -1, -1};
    for (int32_t f = 0; f < hull->faceCount && wide->enter <= wide->leave; ++f)
    {
        float dist = m3Dot3(hull->faceNormals[f], o) - hull->faceOffsets[f] - slack;
        float denom = m3Dot3(hull->faceNormals[f], d);
        if (denom < 0.0f)
        {
            EnterBy(wide, -dist / denom, f);
        }
        else if (denom > 0.0f || dist > 0.0f)
        {
            LeaveBy(wide, denom > 0.0f ? -dist / denom : -1.0f, f);
        }
    }
    return wide->enter <= wide->leave;
}

// The face that a ray which begins inside is least far behind, within the margin, or -1.
static int32_t FaceBehind(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float margin)
{
    int32_t behind = -1;
    for (int32_t f = 0; margin > 0.0f && f < hull->faceCount; ++f)
    {
        float deep = hull->faceOffsets[f] - m3Dot3(hull->faceNormals[f], o);
        if (m3Dot3(hull->faceNormals[f], d) < 0.0f && deep >= 0.0f && deep <= margin)
        {
            margin = deep;
            behind = f;
        }
    }
    return behind;
}

m3RayLocalHit m3RayHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float margin, m3HullPass* pass)
{
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    // Nothing of the hull that the ray comes to is further off than the ray goes. That is enough
    // to tell most rays, and the hull's own size is asked only for the rest.
    float reach = m3MaxF(m3AbsF(d.x), m3MaxF(m3AbsF(d.y), m3AbsF(d.z)));
    float asked = pass != NULL ? pass->slack : 0.0f; // 0 in the first look, for the hull's own
    float slack = asked > 0.0f ? 3.0f * asked : (pass != NULL ? m3RaySlack(o, reach) : 0.0f);
    HullCrossing own;
    if (!CrossHull(o, d, hull, slack, &own))
    {
        return out;
    }
    int32_t face = own.enterBy >= 0 ? own.enterBy : FaceBehind(o, d, hull, margin);
    bool hit = face >= 0 && own.enter <= own.leave;
    if (hit) // else it passes, or started inside: no front-face hit
    {
        out.fraction = own.enter;
        out.normal = hull->faceNormals[face];
        out.hit = 1;
    }
    // Inside there is nothing to pass, and a wider hull can be entered by another face only where
    // two come close together.
    bool clear =
        own.enterBy < 0
            ? own.begins < -slack
            : hit && (own.enter - own.before) * -m3Dot3(hull->faceNormals[face], d) > slack;
    if (pass != NULL && !clear)
    {
        HullCrossing wide;
        if (asked == 0.0f)
        {
            slack = m3RaySlack(o, m3MinF(reach, HullExtent(hull)));
        }
        if (!CrossWide(o, d, hull, slack, &wide) || (hit && face == wide.enterBy))
        {
            return out;
        }
        pass->shape = 0;
        pass->from = wide.enter;
        pass->hit = hit ? out.fraction : 1.0f;
        pass->slack = asked > 0.0f ? asked : slack;
        pass->o = o;
        pass->d = d;
        pass->hull = hull;
    }
    return out;
}

bool m3CrossWideHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float slack, float* enter,
                     float* leave, int32_t* face)
{
    HullCrossing wide;
    if (!CrossWide(o, d, hull, slack, &wide))
    {
        return false;
    }
    *enter = wide.enter;
    *leave = wide.leave;
    *face = wide.enterBy;
    return true;
}
