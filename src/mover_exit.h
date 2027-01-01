// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Where a mover that is in something comes out.

#ifndef MAUL3D_SRC_MOVER_EXIT_H
#define MAUL3D_SRC_MOVER_EXIT_H

#include "mover_plane.h"
#include "world_internal.h"

enum
{
    M3_EXIT_BODIES = 8,
    M3_EXIT_PLANES = 8
};

typedef struct m3MoverExit
{
    m3Vec3 way; // from the center to the nearest place where it is clear
    // What it leaves on the way, seen from where it is.
    m3MoverPlane planes[M3_EXIT_PLANES];
    int32_t planeCount;
    int32_t bodies[M3_EXIT_BODIES]; // the moving bodies that shape the way too, ascending
    int32_t bodyCount;
} m3MoverExit;

// Looks for the nearest place where a mover that overlaps what holds it is clear of it.
// Static bodies hold. Without a filter nothing else does: a game gives its character a body of
// its own, which moves, and leaves that out of the answer, so what moves must not decide the
// way. With one the host has said what the mover meets, and a moving body that the middle line
// is in holds as well. False where
// nothing is overlapped by more than 1 mm, and where no place is within twice the mover's
// length, or none that is no further than sixty times the overlap. Its middle line goes
// through nothing on the way that it is not in where it is; only where it is in something,
// so that no side is known to be the right one, it may go through what the mover overlaps,
// and where the whole line is in something, through anything.
M3_NODISCARD bool m3FindMoverExit(const m3World* world, const m3MoverProbe* at, m3MoverExit* out);

// Whether a shape's body holds the mover that the exit is for.
M3_NODISCARD bool m3MoverIsHeldBy(const m3World* world, int32_t shape, const m3MoverExit* out);

#endif // MAUL3D_SRC_MOVER_EXIT_H
