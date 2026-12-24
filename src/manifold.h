// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contact geometry kernels shared by the narrow phase (narrowphase.c):
// the pair-independent pieces of manifold building.

#ifndef MAUL3D_SRC_MANIFOLD_H
#define MAUL3D_SRC_MANIFOLD_H

#include "distance.h"
#include "world_internal.h"

// Shape types run from m3_sphereShape (0) to m3_heightFieldShape.
#define M3_SHAPE_TYPE_COUNT (m3_heightFieldShape + 1)

// Contacts exist slightly before touch so the solver can catch
// approaches speculatively.
#define M3_SPECULATIVE_DISTANCE M3_AABB_MARGIN

void m3SphereWorldCenter(const m3World* world, int32_t shape, double* cx, double* cy, double* cz);
m3Vec3 m3AnchorFromCom(const m3World* world, int32_t body, double px, double py, double pz);
void m3DeepPointInHull(const m3HullData* hull, m3Vec3 q, m3Vec3* normalOut, float* coreSepOut,
                       m3Vec3* onHullOut);
m3Manifold m3CollideSegmentHull(const m3HullData* hull, m3Vec3 p1, m3Vec3 p2, float radius);
void m3CollideMeshConvex(m3World* world, m3Manifold* fresh, int32_t meshShape, int32_t otherShape,
                         int meshIsA);
void m3CollideHeightFieldConvex(m3World* world, m3Manifold* fresh, int32_t hfShape,
                                int32_t otherShape, int hfIsA);
void m3CollideVoxelConvex(m3World* world, m3Manifold* fresh, int32_t voxelShape, int32_t otherShape,
                          int voxelIsA);

// Picks at most four of count contact points spanning the widest patch
// on the plane of normal: the deepest, the farthest from it, the one
// making the largest triangle with those two, and the one reaching
// farthest outside that triangle. Ties go to the lower index. Writes the
// chosen indices in ascending order, each in [0, count), and returns how
// many.
int32_t m3ReduceContactPoints(const m3Vec3* points, const float* separations, int32_t count,
                              m3Vec3 normal, int32_t out[M3_MANIFOLD_MAX_POINTS]);

// Where the step now running takes a body, in the frame of the ground it is
// on, as if no contact held it. Ground in many pieces is static, so this is
// all the two move against each other.
typedef struct m3GroundMotion
{
    m3Vec3 center; // of the body's mass, as the step begins
    m3Vec3 way;    // of the center
    m3Vec3 turn;   // about it, in radians
} m3GroundMotion;

// The motion by the speed and the spin the body begins the step with. What
// the step adds is left out on purpose: gravity, forces, torque, damping and
// joints. Under a body at rest the ground takes that up, so it closes no gap.
// And a sleeping body's points must hang on nothing that can change while it
// sleeps, or a restored world would pick others: its speed is nought, and so
// is its way at every length of the step.
m3GroundMotion m3MotionOverGround(const m3World* world, const m3Transform* ground, int32_t body);

// The separation a point of a contact ends the step with, where the body
// closes in on the ground there; the normal points to the body.
static inline float m3SeparationThen(const m3GroundMotion* motion, m3Vec3 point, m3Vec3 normal,
                                     float separation)
{
    m3Vec3 way = m3Add3(motion->way, m3Cross3(motion->turn, m3Sub3(point, motion->center)));
    return separation + m3MinF(m3Dot3(way, normal), 0.0f);
}

// Up to where a point carries, by the separation the deepest one ends the
// step with. One that ends in the ground carries however deep another is.
static inline float m3CarriesUpTo(float deepestThen)
{
    return m3MaxF(deepestThen + 0.1f * M3_SPECULATIVE_DISTANCE, 0.0f);
}

// The same choice for a body on ground in many pieces, whose points lie at
// any height: those of the floor below a step are within reach too. Such a
// point pushes only when it would close within the step. Under a body at rest
// it does not, and must not take the place of one that carries; under one
// that lands it does, and counts in full. So each point counts by its
// separation at the end of the step. Where the center of the body is, which
// way it is held down, by what and how long the step is makes no difference
// to a body at rest.
int32_t m3ReduceGroundPoints(const m3Vec3* points, const float* separations, int32_t count,
                             m3Vec3 normal, const m3GroundMotion* motion,
                             int32_t out[M3_MANIFOLD_MAX_POINTS]);

// Deterministic tangent basis: ONE fixed rule (the world axis with the
// smallest absolute normal component, ties broken x before y before
// z), because the friction rows are order-sensitive downstream.
void m3MakeTangentBasis(m3Vec3 normal, m3Vec3* t1, m3Vec3* t2);

// GJK proxy for one shape in its local frame (spheres and capsules
// borrow the caller's scratch for their point storage).
m3DistanceProxy m3MakeShapeProxy(const m3World* world, int32_t shape, m3Vec3 scratch[2]);

// Hull versus hull: the separating axis test over both hulls' faces and
// the edge pairs that form Minkowski faces, then face clipping or the
// edge closest-point contact. B is given in A's frame; the manifold is
// in A's frame with the A-to-B normal, at most four points spread over
// the patch.
m3Manifold m3CollideHulls(const m3HullData* hullA, const m3HullData* hullB, m3Quat q, m3Vec3 p);

// Pure collide kernels (world-independent, tested in isolation).
// Normals point from A to B. d is the center offset B minus A in
// floats (exact enough near contact).
m3Manifold m3CollideSpheres(m3Vec3 d, float radiusA, float radiusB);

// Plane (A) versus sphere (B): dist is the signed distance of the
// sphere center above the plane, computed in double by the caller.
m3Manifold m3CollidePlaneSphere(m3Vec3 planeNormal, float dist, float radius);

#endif // MAUL3D_SRC_MANIFOLD_H
