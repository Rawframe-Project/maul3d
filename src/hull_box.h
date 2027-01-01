// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a hull that is a box needs to be told apart, or its edges left out,
// before the full test.

#ifndef MAUL3D_SRC_HULL_BOX_H
#define MAUL3D_SRC_HULL_BOX_H

#include "world_internal.h"

// Measures a hull. One that is no box gets a box with isBox 0.
void m3MeasureHullBox(const m3HullData* hull, m3HullBox* out);

// Two boxes, B placed in A's frame.
typedef struct m3BoxPair
{
    const m3HullBox* a;
    const m3HullBox* b;
    float turn[3][4]; // of an axis of A with each of B's, a cosine
    float off[3];     // from A's center to B's, along A's axes
    float margin;     // by which rounding may set the numbers here off those of the full test
} m3BoxPair;

// Places B, and returns how far the boxes are apart along the axis of a face
// at the most: the full test finds the same within the margin.
float m3PlaceBoxes(const m3HullBox* a, const m3HullBox* b, m3Quat q, m3Vec3 p, m3BoxPair* out);

// The directions of edges along whose axes the boxes may be apart by more than
// least: bit 3 i + k for A's direction i with B's direction k. All but
// parallel ones are always among them.
uint32_t m3BoxEdgesOver(const m3BoxPair* pair, float least);

#endif // MAUL3D_SRC_HULL_BOX_H
