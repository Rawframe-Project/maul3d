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

#include "ray_seam.h"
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

// A ray that meets the hull wider by the slack, and not its own one by the same face, passes it
// by a hair. On which side is a sum over all faces that it is outside of there: one that runs a
// hair above two boxes along their seam is beside each of them and above both.
// - A face that it has left, or runs along, makes an edge with the one that it comes to last. The
//   side of an edge is the mean of its two normals that is across the ray.
// - A face that it is still in front of counts if the ray runs along it, no further off at one
//   end of the hull than rounding, or if it is the one that the ray enters by too late.
static m3HullPass PassingOf(m3Vec3 o, m3Vec3 d, const m3HullData* hull, const HullCrossing* own,
                            const HullCrossing* wide, float slack)
{
    m3Vec3 n = hull->faceNormals[wide->enterBy];
    float t = -(m3Dot3(n, o) - hull->faceOffsets[wide->enterBy]) / m3Dot3(n, d);
    bool left = own->enter > own->leave && own->leaveBy >= 0;
    float at = left ? m3MaxF(own->leave, wide->enter) : t;
    m3Vec3 last = hull->faceNormals[own->enterBy];
    float in = -m3Dot3(last, d);
    float flat = 2.0f * slack / m3MaxF(wide->leave - wide->enter, FLT_MIN);
    m3Vec3 side = {0.0f, 0.0f, 0.0f};
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        m3Vec3 face = hull->faceNormals[f];
        float out = m3Dot3(face, d);
        // The crossing knows its own faces, whatever the rounding at this place says.
        bool known = f == (left ? own->leaveBy : own->enterBy);
        bool outside = known || m3Dot3(face, o) - hull->faceOffsets[f] + at * out > 0.0f;
        if (!outside || f == wide->enterBy)
        {
            continue;
        }
        if (out >= 0.0f)
        {
            m3Vec3 edge = m3Add3(m3MulSV3(in, face), m3MulSV3(out, last));
            side = m3Add3(side, m3MulSV3(1.0f / (in + out), edge));
        }
        else if (known || -out < flat)
        {
            side = m3Add3(side, face);
        }
    }
    return (m3HullPass){0, false, true, wide->enter, wide->leave, t, n, side};
}

// A ray that begins within the slack of the hull and runs along faces of it, as down a wall
// from a point on it. It comes to nothing there, but closes what it meets further on.
M3_NODISCARD static bool RunsAlong(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float slack,
                                   float leave, m3HullPass* pass)
{
    float nearest = -slack; // for one that begins a hair behind a face
    m3Vec3 behind = {0.0f, 0.0f, 0.0f};
    m3Vec3 side = {0.0f, 0.0f, 0.0f};
    bool outside = false;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        m3Vec3 n = hull->faceNormals[f];
        float dist = m3Dot3(n, o) - hull->faceOffsets[f] + 0.5f * leave * m3Dot3(n, d);
        behind = dist >= nearest ? n : behind;
        nearest = m3MaxF(dist, nearest);
        side = dist > 0.0f ? m3Add3(side, n) : side;
        outside = outside || dist > 0.0f;
    }
    *pass = (m3HullPass){
        0, false, false, 0.0f, leave, 0.0f, {0.0f, 0.0f, 0.0f}, outside ? side : behind};
    return outside || m3Dot3(behind, behind) > 0.0f;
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
    float slack = pass != NULL ? m3RaySlack(o, reach) : 0.0f;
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
        slack = m3RaySlack(o, m3MinF(reach, HullExtent(hull)));
        if (!CrossWide(o, d, hull, slack, &wide) || (hit && face == wide.enterBy))
        {
            return out;
        }
        if (wide.enterBy >= 0)
        {
            *pass = PassingOf(o, d, hull, &own, &wide, slack);
        }
        else
        {
            pass->shape = RunsAlong(o, d, hull, slack, wide.leave, pass) ? 0 : -1;
        }
    }
    return out;
}
