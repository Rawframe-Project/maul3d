// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#ifndef MAUL3D_SRC_SOFTBODY_EDGES_H
#define MAUL3D_SRC_SOFTBODY_EDGES_H

#include "softbody_hold.h"

#define M3_SOFT_LANES 8

// What a sweep over the edges of one soft body works in.
typedef struct m3SoftSweep
{
    m3World* world;
    const struct m3SoftStep* step;
    m3SoftHolds* holds;
    int32_t slot;
    int32_t bend; // the first of the edges that hold a bend
    const uint16_t* endA;
    const uint16_t* endB;
    float alpha; // compliance over the substep's square
    float bendAlpha;
    int32_t blocks;
    uint16_t starts[M3_MAX_SOFTBODY_EDGES + 1]; // the first edge of each block
    float ways[M3_MAX_SOFTBODY_PARTICLES][4];   // since the substep began, then the inverse mass
    // Of an edge: how far a was from b when the substep began, its rest length, and
    // what it has been pushed by since.
    float gapX[M3_MAX_SOFTBODY_EDGES + M3_SOFT_LANES];
    float gapY[M3_MAX_SOFTBODY_EDGES + M3_SOFT_LANES];
    float gapZ[M3_MAX_SOFTBODY_EDGES + M3_SOFT_LANES];
    float rests[M3_MAX_SOFTBODY_EDGES + M3_SOFT_LANES];
    float totals[M3_MAX_SOFTBODY_EDGES + M3_SOFT_LANES];
} m3SoftSweep;

// Puts the edges from one to another in the order they are solved in, so that those
// that share no particle stand together. A solid one has particles on all sides and
// goes by colors. A sheet or a rope keeps its order in layers: in colors it would
// stretch by a third more, and a rope to four times that.
void m3LaySoftEdges(m3World* world, int32_t slot, int32_t from, int32_t to, bool solid);

// Holds the edges of a soft body at their lengths, in their order and then back.
// One way alone lets rounding grow: a particle's velocity is the difference of its
// last two places, so a substep is x' = G(2x - x_last) for the sweep's map G, and
// that grows wherever an eigenvalue of G is complex. There and back again the map is
// symmetric, with eigenvalues from 0 to 1 for any edges, masses, pins and compliances.
void m3SweepSoftEdges(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds);

#endif // MAUL3D_SRC_SOFTBODY_EDGES_H
