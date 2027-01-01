// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at the places where hulls meet.
//
// Each hull rounds a ray into its own frame. One that goes down the seam of two boxes can so
// pass outside both and through the floor they make. A hull alone cannot tell: a ray a hair
// above a floor passes the side of the next box just as closely, and that one is free.
//
// What tells them apart is the rays beside it. Sixteen are laid around the ray, two roundings
// off, and the hulls are made one rounding larger. While one of the sixteen has met none of
// them there is room for the ray too, and it goes by. Where the last of them comes into a hull
// there is no room left, and the ray is stopped there.
//
// The rounding is the largest of the hulls it passes. A small box beside a wide slab may be
// passed by more than its own, so a ray that passes anything looks for its neighbors again.

#include "ray_seam.h"

#include "ray_hull.h"
#include "world_internal.h"

bool m3LooksAgain(m3RaySeams* seams)
{
    for (int32_t k = 0; k < seams->count; ++k)
    {
        seams->slack = m3MaxF(seams->slack, seams->passes[k].slack);
    }
    seams->count = 0;
    return seams->slack > 0.0f;
}

void m3NotePass(m3RaySeams* seams, const m3HullPass* pass)
{
    int32_t at = seams->count;
    while (at > 0 &&
           (pass->from < seams->passes[at - 1].from || (pass->from == seams->passes[at - 1].from &&
                                                        pass->shape < seams->passes[at - 1].shape)))
    {
        --at;
    }
    if (at == M3_RAY_PASSES)
    {
        return;
    }
    seams->count = seams->count < M3_RAY_PASSES ? seams->count + 1 : M3_RAY_PASSES;
    for (int32_t k = seams->count - 1; k > at; --k)
    {
        seams->passes[k] = seams->passes[k - 1];
    }
    seams->passes[at] = *pass;
}

enum
{
    k_beside = 16 // rays around the ray; with eight one in a corner of a room has no room
};

// The way of one of the rays beside in one hull; none of it when it leaves before it enters.
typedef struct Span
{
    float enter;
    float leave;
    int32_t face; // that it enters by, -1 when it begins inside
} Span;

typedef struct SeamMap
{
    Span spans[M3_RAY_PASSES][k_beside];
} SeamMap;

// The offsets of the rays beside, across the ray. The first four lie a quarter turn apart, and
// the next four between them: where half of the way is free, one of the first four tells.
static void LayBeside(m3Vec3 d, float off, m3Vec3 offsets[k_beside])
{
    const float cosines[5] = {1.0f, 0.92387953f, 0.70710678f, 0.38268343f, 0.0f};
    m3Vec3 along = m3Normalize3(d);
    m3Vec3 axis = m3AbsF(along.x) < 0.6f ? (m3Vec3){1.0f, 0.0f, 0.0f} : (m3Vec3){0.0f, 1.0f, 0.0f};
    m3Vec3 u = m3MulSV3(off, m3Normalize3(m3Cross3(along, axis)));
    m3Vec3 v = m3Cross3(along, u);
    const int32_t order[4] = {0, 2, 1, 3};
    for (int32_t i = 0; i < k_beside / 4; ++i)
    {
        float cosine = cosines[order[i]];
        float sine = cosines[4 - order[i]];
        m3Vec3 a = m3Add3(m3MulSV3(cosine, u), m3MulSV3(sine, v));
        m3Vec3 b = m3Sub3(m3MulSV3(cosine, v), m3MulSV3(sine, u));
        offsets[4 * i] = a;
        offsets[4 * i + 1] = b;
        offsets[4 * i + 2] = m3MulSV3(-1.0f, a);
        offsets[4 * i + 3] = m3MulSV3(-1.0f, b);
    }
}

// Lays the rays beside through the hulls of one kind. False when one of them meets no hull, so
// that there is room all the way.
M3_NODISCARD static bool MapSeams(const m3RaySeams* seams, bool sensor, m3Vec3 d, SeamMap* map)
{
    int32_t count = 0;
    for (int32_t k = 0; k < seams->count; ++k)
    {
        count += seams->passes[k].sensor == sensor ? 1 : 0;
    }
    if (count < 2)
    {
        return false; // a hull alone makes no seam
    }
    m3Vec3 offsets[k_beside];
    LayBeside(d, 2.0f * seams->slack, offsets);
    for (int32_t i = 0; i < k_beside; ++i)
    {
        bool meets = false;
        for (int32_t k = 0; k < seams->count; ++k)
        {
            const m3HullPass* pass = &seams->passes[k];
            Span* span = &map->spans[k][i];
            *span = (Span){1.0f, 0.0f, -1};
            m3Vec3 o = m3Add3(pass->o, m3InvRotateVec3(pass->turn, offsets[i]));
            if (pass->sensor == sensor && m3CrossWideHull(o, pass->d, pass->hull, seams->slack,
                                                          &span->enter, &span->leave, &span->face))
            {
                meets = true;
            }
        }
        if (!meets)
        {
            return false;
        }
    }
    return true;
}

// Whether each of the rays beside has come into a hull since this place, or is in one.
M3_NODISCARD static bool IsClosedAt(const SeamMap* map, int32_t count, float since, float at)
{
    for (int32_t i = 0; i < k_beside; ++i)
    {
        bool met = false;
        for (int32_t k = 0; k < count && !met; ++k)
        {
            const Span* span = &map->spans[k][i];
            met = span->enter <= at && span->enter <= span->leave &&
                  ((span->face >= 0 && span->enter > since) || span->leave >= at);
        }
        if (!met)
        {
            return false;
        }
    }
    return true;
}

// The next place where a ray beside comes into a hull and the way is closed: the pass, and the
// face that it comes in by.
typedef struct Closing
{
    float at;
    int32_t pass; // -1 when there is none
    int32_t face;
} Closing;

static Closing NextClosing(const SeamMap* map, int32_t count, float since, uint32_t done)
{
    Closing next = {2.0f, -1, -1};
    for (int32_t k = 0; k < count; ++k)
    {
        for (int32_t i = 0; i < k_beside && (done >> k & 1u) == 0; ++i)
        {
            const Span* span = &map->spans[k][i];
            if (span->face >= 0 && span->enter > since && span->enter < next.at &&
                span->enter <= span->leave && IsClosedAt(map, count, since, span->enter))
            {
                next = (Closing){span->enter, k, span->face};
            }
        }
    }
    return next;
}

// Where a ray meets the plane of a face that it comes down to.
static float MeetsFace(const m3HullPass* pass, int32_t face)
{
    m3Vec3 n = pass->hull->faceNormals[face];
    return (pass->hull->faceOffsets[face] - m3Dot3(n, pass->o)) / m3Dot3(n, pass->d);
}

// The ray itself is stopped at a face of the hull, as long as it is beside it there: the one
// that the ray beside came in by or the one that it comes to itself, whichever lies nearer to
// where the way closed. In a seam the first may be a side. False when the hull alone stops the
// ray before, or when it is not so close.
M3_NODISCARD static bool StopsAt(const m3HullPass* pass, const Closing* closing, m3SeamStop* stop)
{
    float enter;
    float leave;
    int32_t face;
    if (!m3CrossWideHull(pass->o, pass->d, pass->hull, 2.0f * pass->slack, &enter, &leave, &face))
    {
        return false;
    }
    float at = MeetsFace(pass, closing->face);
    float own = face >= 0 ? MeetsFace(pass, face) : at;
    bool isOwn = face >= 0 && m3AbsF(own - closing->at) < m3AbsF(at - closing->at);
    face = isOwn ? face : closing->face;
    at = isOwn ? own : at;
    stop->shape = pass->shape;
    stop->fraction = m3MinF(m3MaxF(at, enter), leave);
    stop->normal = m3RotateVec3(pass->turn, pass->hull->faceNormals[face]);
    return stop->fraction <= pass->hit;
}

int32_t m3FindSeamStops(const m3RaySeams* seams, m3Vec3 d, m3SeamStop stops[M3_RAY_PASSES])
{
    SeamMap map;
    int32_t count = 0;
    for (int32_t kind = 0; kind < 2; ++kind)
    {
        if (!MapSeams(seams, kind != 0, d, &map))
        {
            continue;
        }
        uint32_t done = 0;
        float since = 0.0f;
        Closing next = NextClosing(&map, seams->count, since, done);
        while (next.pass >= 0)
        {
            done |= 1u << next.pass;
            if (StopsAt(&seams->passes[next.pass], &next, &stops[count]))
            {
                ++count;
                since = next.at;
            }
            next = NextClosing(&map, seams->count, since, done);
        }
    }
    return count;
}
