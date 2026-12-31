// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The part of the walk over the bodies that move which goes past those that do not.

#include "moving.h"

bool m3WalkOn(const m3World* world, m3MovingWalk* walk)
{
    while (walk->next < walk->end)
    {
        walk->left = m3MovingBytes(world, walk->next, walk->end - walk->next);
        walk->next += 8;
        if (walk->left != 0)
        {
            return true;
        }
        // Where nobody moves, four times as many at once.
        while (walk->next + 32 <= walk->end &&
               (m3MovingBytes(world, walk->next, 8) | m3MovingBytes(world, walk->next + 8, 8) |
                m3MovingBytes(world, walk->next + 16, 8) |
                m3MovingBytes(world, walk->next + 24, 8)) == 0)
        {
            walk->next += 32;
        }
    }
    return false;
}
