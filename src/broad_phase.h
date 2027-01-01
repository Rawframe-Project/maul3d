// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase: internal declarations.

#ifndef MAUL3D_SRC_BROAD_PHASE_H
#define MAUL3D_SRC_BROAD_PHASE_H

#include "world_internal.h"

// Broadphase v1 (the swappable seam): fills pairKeys in canonical
// ascending key order from fat AABBs; the dynamic tree replaces the
// scan in 2b behind this same contract. A table too small for every
// pair keeps those that rank first (pair_rank.h) and counts the rest in pairsDropped.
// False on a short scratch, which the world's sizing rules out.
M3_NODISCARD bool m3UpdatePairs(m3World* world, float dt);
// The step scratch the pair update takes for a world of shapeCapacity
// shapes.
int64_t m3PairUpdateScratchBytes(int32_t shapeCapacity, int32_t pairCapacity);

// Whether the leaf of every shape on a static body holds its fresh bounds, as
// the calls that move or change one leave it. For an assertion.
M3_NODISCARD bool m3StandingLeavesHold(const m3World* world);

// Brings every leaf that does not hold its shape's bounds along. A world built
// by the API has none, awake bodies included, whose leaves follow them at the
// end of a step, so nothing moves; a snapshot from outside may have one, and
// a step does not look for it.
void m3MendLeaves(m3World* world);

void m3FreezeDiscoverPairs(m3World* world, int32_t body);

// Pairs between shapes on static or sleeping bodies are cold: only the
// frozen buffer carries them, which freezes fill and a restore rebuilds
// from the world it restores. A change that makes or breaks such a pair
// without a freeze must reach the buffer, or a restored world goes on
// differently from the one it was taken of.
//
// m3WakeAroundShape wakes every sleeping dynamic body with a shape whose
// bounds overlap the shape's (every one, for a plane), so that each pair
// the shape makes or breaks is hot and found afresh. A static shape's
// changes call it: its creation, a move, a new filter, its body enabled or
// disabled or turned static. Every shape that is destroyed does but a sensor,
// which holds nothing. m3WakeAroundBody does it for each of a body's shapes.
void m3WakeAroundShape(m3World* world, int32_t shape);
void m3WakeAroundBody(m3World* world, int32_t body);

// A height field shapes the contacts of the fields it touches
// (heightfield_window.c), so a change to it restarts the stillness of
// their bodies, and the pairs that rest there rebuild once more.
// m3WakeAroundShape does it for every change it is called for.
void m3RestartSeams(m3World* world, int32_t shape);

// A parked car hovers on the rays of its wheels, and its chassis can be well
// above the ground: wakes every one with a wheel's ray in the region.
void m3WakeCarsOver(m3World* world, const double lo[3], const double hi[3]);

// A new shape's cold pairs: around a static body's it wakes, and a
// sleeping body's it files in the frozen buffer, as the body's freeze
// would have.
void m3ShapeJoinsColdPairs(m3World* world, int32_t shape);

// A destroyed shape's pairs die with it: the manifold of each pair it is
// in becomes a pair that never touched, and the next pair update drops
// the keys it left in the frozen buffer, not those its slot's next shape
// files there before that update. Its slot's next shape then starts with
// no touch, no warm-start impulse and no end event of the dead shape's.
// It costs the shape's own pairs, and once after each change of the pair
// list, a pass over the pairs and the shape slots.
void m3ForgetShapePairs(m3World* world, int32_t shape);

// Has the shape's contacts tested anew at the next step, where they would go on
// from an earlier one (kept_contact.c): what they go on from has changed.
void m3ForgetFullTests(m3World* world, int32_t shape);
// Drops, at the next pair update, the keys the shape has in the frozen
// buffer now, as a destroy does.
void m3ForgetFrozenPairs(m3World* world, int32_t shape);

// The 2a brute-force scan, kept as the referee: on any scene the tree
// path must produce the identical pair list (a test gate).
void m3UpdatePairsBruteForce(m3World* world);

// The kind bits of a shape's leaf.
uint32_t m3ProxyMask(const m3World* world, int32_t shape);

// The same by the types of the body and the shape.
uint32_t m3ProxyKind(uint8_t bodyType, uint8_t type);

// Fat world bounds of a shape (double, margin included).
void m3ShapeFatAabb(const m3World* world, int32_t shape, double lo[3], double hi[3]);

// Brings the tree's boxes of a body's shapes along. Whatever moves a body or
// changes its shapes calls it, since every query finds a shape by its box: the
// step, a teleport, a character's move and stance, a new geometry.
void m3RefreshBodyProxies(m3World* world, int32_t body);

// Gives a shape's leaf a new box, whether it has left the old one or not.
void m3RenewProxy(m3World* world, int32_t shape);
// The same for bodies in a list. leaves is scratch, a byte for each.
void m3RefreshProxiesOf(m3World* world, const int32_t* bodies, int32_t count, uint8_t* leaves);

// Lists the places of the hot pairs (m3PairHot) by a look at every pair: when the wake
// pass has woken somebody after the pair update listed them.
void m3ListHotPairs(m3World* world);

#endif // MAUL3D_SRC_BROAD_PHASE_H
