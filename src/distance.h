// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// GJK distance and time of impact: internal declarations.
//
// Altered from Box3D's types.h.
// Theirs: what the queries take and return, the sweep and the states of a time of impact.
// Ours: the ray cast and the bound on the turn.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_DISTANCE_H
#define MAUL3D_SRC_DISTANCE_H

#include "core.h"

// GJK distance between convex proxies, results in frame A. The mesh
// manifolds, the queries and the time of impact build on this kernel.
#define M3_MAX_GJK_ITERATIONS 32

typedef struct m3DistanceProxy
{
    const m3Vec3* points;
    int32_t count;
    float radius;
} m3DistanceProxy;

typedef struct m3DistanceInput
{
    m3DistanceProxy proxyA;
    m3DistanceProxy proxyB;
    m3Quat q; // rotation of B in A's frame
    m3Vec3 p; // position of B in A's frame (caller localizes doubles)
    bool useRadii;
} m3DistanceInput;

typedef struct m3DistanceOutput
{
    m3Vec3 pointA; // frame A
    m3Vec3 pointB;
    m3Vec3 normal;  // A toward B (zero on overlap)
    float distance; // zero on overlap
    int32_t iterations;
    uint32_t featureA; // bit i set when A's point i is in the final simplex
} m3DistanceOutput;

m3DistanceOutput m3ShapeDistance(const m3DistanceInput* input);

// Sweep of one body's center of mass and rotation across a step, in a
// float frame the caller re-centered on the fast body's starting center
// of mass, so doubles never enter the kernel.
typedef struct m3Sweep
{
    m3Vec3 localCenter; // COM in the body frame
    m3Vec3 c1;          // begin COM, re-centered
    m3Vec3 c2;          // end COM, re-centered
    m3Quat q1;
    m3Quat q2;
} m3Sweep;

m3Transform m3GetSweepTransform(const m3Sweep* sweep, float time);

// The fastest the swept rotation turns, in radians per unit of sweep
// time.
float m3SweepAngularRateBound(const m3Sweep* sweep);

// How often a sweep looks before it gives up. Two or three times are enough for one that does
// not turn. One that turns fast and comes near slowly goes by small steps.
#define M3_SWEEP_LOOKS 512

// How fast the turn of a sweep takes a core point along: the axis, which stays the same all
// the way, times the most that any point goes in a unit of sweep time. Along a direction n
// no point goes faster than the length of its cross product with n: a rod that spins flat
// over the ground does not come nearer to it by that.
m3Vec3 m3SweepTurn(const m3Sweep* sweep, const m3DistanceProxy* proxy);

typedef struct m3TOIInput
{
    m3DistanceProxy proxyA; // the target shape
    m3DistanceProxy proxyB; // the fast shape
    m3Sweep sweepA;
    m3Sweep sweepB;
    float maxFraction;
} m3TOIInput;

typedef enum m3TOIState
{
    m3_toiStateUnknown = 0,
    m3_toiStateFailed,
    m3_toiStateOverlapped,
    m3_toiStateHit,
    m3_toiStateSeparated,
} m3TOIState;

typedef struct m3TOIOutput
{
    m3TOIState state;
    float fraction;
    m3Vec3 normal; // A toward B at the hit (valid on hit only)
} m3TOIOutput;

// Time of impact by conservative advancement over both sweeps. A hit
// stops where rounded surfaces overlap by a linear slop, or where sharp
// cores are a slop apart; a pair already that close at the start
// reports overlapped.
m3TOIOutput m3TimeOfImpact(const m3TOIInput* input);

// Time of impact for sweeps that do not turn, as a shape cast's are: a
// GJK ray cast (van den Bergen) of B's path against A's core grown by
// the target distance. It keeps m3TimeOfImpact's target, tolerance and
// stop rule and returns its states; a sweep that turns goes to
// m3TimeOfImpact. boxA is m3ProxyIsBox(&input->proxyA), which a caller
// that culls by the box has already worked out.
m3TOIOutput m3CastTimeOfImpact(const m3TOIInput* input, bool boxA);

// The same cast in A's frame, against many shapes A that share one sweep, as the pieces of a
// mesh do: what does not depend on the piece is worked out once. m3CastAlong fills in the
// rest, and is only for a cast that does not turn.
typedef struct m3PathCast
{
    m3DistanceInput in; // B placed at fraction 0
    m3Vec3 path;        // B's motion over the whole sweep, frame A
    m3Quat qA;          // A's rotation, to turn the normal back
    float target;
    float tolerance;
    float maxFraction;
    bool turns;        // one of the sweeps turns
    bool boxA;         // A is a box hull in m3BuildBoxHull's order
    bool placed;       // B's points are placed below: it has at most two
    m3Vec3 placedB[2]; // B's points in A's frame at fraction 0
} m3PathCast;

void m3BeginPathCast(m3PathCast* rc, const m3Sweep* sweepA, const m3Sweep* sweepB,
                     const m3DistanceProxy* proxyB);
m3TOIOutput m3CastAlong(m3PathCast* rc, const m3DistanceProxy* proxyA, bool boxA,
                        float maxFraction);

// Whether a proxy is a box hull as m3BuildBoxHull lays it out: eight
// corners at the signs of its half extents, in that order. The half
// extents are its corner 6.
M3_NODISCARD bool m3ProxyIsBox(const m3DistanceProxy* proxy);

#endif // MAUL3D_SRC_DISTANCE_H
