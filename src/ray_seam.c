// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at the places where hulls meet.
//
// Each hull rounds a ray into its own frame. One that goes down the seam of two boxes can so
// pass outside both and through the floor they make. A hull alone cannot tell: a ray a hair
// above a floor passes the side of the next box just as closely, and that one is free. What
// tells them apart is the neighbor. Where the hulls that the ray passes by a hair at one place
// lie all on one side of it, it goes by; where they lie around it there is no gap, and it
// meets them. maul2d has the same rule, with a left and a right for the sides.

#include "ray_seam.h"

#include "world_internal.h"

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

// Whether the sides of the passes at one place leave no half of the way around the ray free.
// They do when one of them is the first, and all others follow within half a turn.
M3_NODISCARD static bool Surrounds(const m3Vec3* sides, int32_t count, m3Vec3 along)
{
    const float flat = 1.0e-3f; // two faces on each other are opposite but for rounding
    for (int32_t i = 0; i < count; ++i)
    {
        bool first = true;
        for (int32_t k = 0; k < count && first; ++k)
        {
            float turn = m3Dot3(m3Cross3(sides[i], sides[k]), along);
            first = turn > flat || (turn > -flat && m3Dot3(sides[i], sides[k]) > 0.0f);
        }
        if (first)
        {
            return false;
        }
    }
    return count > 0;
}

bool m3SeamStops(const m3RaySeams* seams, int32_t pass, m3Vec3 d, float* fraction)
{
    const m3HullPass* own = &seams->passes[pass];
    if (!own->comes || own->fraction > 1.0f)
    {
        return false; // it begins on the surface, and may leave it
    }
    m3Vec3 along = m3Normalize3(d);
    m3Vec3 sides[M3_RAY_PASSES];
    int32_t count = 0;
    for (int32_t k = 0; k < seams->count; ++k)
    {
        const m3HullPass* other = &seams->passes[k];
        m3Vec3 side = m3Sub3(other->side, m3MulSV3(m3Dot3(other->side, along), along));
        float length = m3Length3(side);
        if (other->from <= own->from && other->until >= own->from && other->sensor == own->sensor &&
            length > 1.0e-6f)
        {
            sides[count++] = m3MulSV3(1.0f / length, side);
        }
    }
    *fraction = own->fraction;
    return Surrounds(sides, count, along);
}
