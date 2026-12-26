// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts of two hulls, or of a hull and a plane, that go on over the steps
// (kept_contact.c).

#ifndef MAUL3D_SRC_KEPT_CONTACT_H
#define MAUL3D_SRC_KEPT_CONTACT_H

#include "world_internal.h"

// Whether a pair's contact may go on over steps, by the shapes' types and
// sensor flags: two hulls, or a hull and a plane, and none a sensor, whose
// overlap has to be told as it is.
M3_NODISCARD static inline bool m3MayKeep(const uint8_t* types, const uint8_t* sensors, int32_t a,
                                          int32_t b)
{
    const uint8_t hull = (uint8_t)m3_hullShape;
    const uint8_t plane = (uint8_t)m3_planeShape;
    return sensors[a] == 0 && sensors[b] == 0 && (types[a] == hull || types[b] == hull) &&
           (types[a] == hull || types[a] == plane) && (types[b] == hull || types[b] == plane);
}

// Whether a contact's points span an area: one on a line or at a corner is
// made anew after a few steps at most.
M3_NODISCARD bool m3HasArea(const m3Manifold* manifold);

// Whether the normal that a full test found still holds for a kept contact.
// Past it the contact keeps its arms and takes a normal made anew.
M3_NODISCARD bool m3NormalStands(const m3World* world, int32_t shapeA, int32_t shapeB,
                                 const m3FullTest* test);

// The contact as it goes on from the pair's last full test: the last one's
// normal, the arms as they were, the separations as the bodies have moved. False when it
// has to be tested anew, and out is then left in any state.
M3_NODISCARD bool m3KeepContact(const m3World* world, int32_t shapeA, int32_t shapeB,
                                const m3FullTest* test, const m3Manifold* last, m3Manifold* out);

// What m3KeepContact needs of a full test made at the bodies' present poses:
// all zeros where the contact is not to be kept.
m3FullTest m3RecordFullTest(const m3World* world, int32_t shapeA, int32_t shapeB,
                            const m3Manifold* found);

#endif // MAUL3D_SRC_KEPT_CONTACT_H
