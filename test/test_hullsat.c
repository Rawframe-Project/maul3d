// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Hull versus hull against an oracle that looks at the axes one by one: the
// search four at a time (src/hull_sat.c) has to pick the same axis, to the
// bit of its normal and its separation, over boxes, drums and random hulls
// that are apart, touch, rest on each other and lie inside one another.

#include "helpers.h"
#include "manifold.h"
#include "shape_state.h"
#include "simd.h"
#include "test_harness.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum
{
    k_shards = 12,
    k_hulls = 24 + k_shards,
    k_pairs = 40000
};

static double Share(uint32_t* state)
{
    *state = *state * 1664525u + 1013904223u;
    return (double)(*state >> 8) / 16777216.0;
}

static float Between(uint32_t* state, float low, float high)
{
    return low + (high - low) * (float)Share(state);
}

M3_NODISCARD static bool SameBits(float a, float b)
{
    uint32_t bitsA;
    uint32_t bitsB;
    memcpy(&bitsA, &a, sizeof(bitsA));
    memcpy(&bitsB, &b, sizeof(bitsB));
    return bitsA == bitsB;
}

// A hull in A's frame, posed as the library poses it.
typedef struct Posed
{
    const m3HullData* hull;
    m3Vec3 corners[M3_HULL_MAX_VERTS];
    m3Vec3 normals[M3_HULL_MAX_FACES];
    float offsets[M3_HULL_MAX_FACES];
} Posed;

static void Pose(Posed* out, const m3HullData* hull, m3Quat q, m3Vec3 p)
{
    out->hull = hull;
    for (int32_t i = 0; i < hull->vertexCount; ++i)
    {
        out->corners[i] = m3Add3(m3RotateVec3(q, hull->vertices[i]), p);
    }
    for (int32_t i = 0; i < hull->faceCount; ++i)
    {
        out->normals[i] = m3RotateVec3(q, hull->faceNormals[i]);
        out->offsets[i] = hull->faceOffsets[i] + m3Dot3(out->normals[i], p);
    }
}

typedef struct Axis
{
    float separation;
    m3Vec3 normal; // from A toward B
    bool edges;
} Axis;

static float LeastAlong(const Posed* h, m3Vec3 axis, float offset)
{
    float least = FLT_MAX;
    for (int32_t i = 0; i < h->hull->vertexCount; ++i)
    {
        least = m3MinF(least, m3Dot3(axis, h->corners[i]) - offset);
    }
    return least;
}

static Axis BestFaceOf(const Posed* ref, const Posed* other, bool flip)
{
    Axis best = {-FLT_MAX, {0.0f, 1.0f, 0.0f}, false};
    for (int32_t f = 0; f < ref->hull->faceCount; ++f)
    {
        float least = LeastAlong(other, ref->normals[f], ref->offsets[f]);
        if (least > best.separation)
        {
            best.separation = least;
            best.normal = flip ? m3Neg3(ref->normals[f]) : ref->normals[f];
        }
    }
    return best;
}

M3_NODISCARD static bool ArcsCross(m3Vec3 a1, m3Vec3 a2, m3Vec3 b1, m3Vec3 b2)
{
    m3Vec3 a = m3Cross3(a1, a2);
    m3Vec3 b = m3Cross3(b1, b2);
    return m3Dot3(b1, a) * m3Dot3(b2, a) < 0.0f && m3Dot3(a1, b) * m3Dot3(a2, b) < 0.0f &&
           m3Dot3(b1, a) * m3Dot3(a2, b) > 0.0f;
}

// The axis of one pair of edges, if it gives one that beats the best.
static void TryPair(const Posed* a, const Posed* b, const m3HullHalfEdge* ea,
                    const m3HullHalfEdge* eb, Axis* best)
{
    m3Vec3 u = a->normals[ea[0].face];
    m3Vec3 v = a->normals[ea[1].face];
    if (!ArcsCross(u, v, m3Neg3(b->normals[eb[0].face]), m3Neg3(b->normals[eb[1].face])))
    {
        return;
    }
    m3Vec3 pA = a->corners[ea[0].origin];
    m3Vec3 pB = b->corners[eb[0].origin];
    m3Vec3 axis =
        m3Cross3(m3Sub3(a->corners[ea[1].origin], pA), m3Sub3(b->corners[eb[1].origin], pB));
    float length = m3Length3(axis);
    if (length < 1.0e-6f)
    {
        return;
    }
    axis = m3MulSV3(1.0f / length, axis);
    axis = m3Dot3(axis, m3Add3(u, v)) < 0.0f ? m3Neg3(axis) : axis;
    float apart = m3Dot3(axis, m3Sub3(pB, pA));
    // As far as the edges only if all corners agree.
    float corners = LeastAlong(b, axis, 0.0f) + LeastAlong(a, m3Neg3(axis), 0.0f);
    apart = corners >= apart - 0.1f * 0.005f ? apart : corners;
    if (apart > best->separation)
    {
        *best = (Axis){apart, axis, true};
    }
}

// The axis the contact goes by, looked at one by one.
static Axis OneByOne(const Posed* a, const Posed* b)
{
    Axis faceA = BestFaceOf(a, b, false);
    Axis faceB = BestFaceOf(b, a, true);
    const float tolerance = 0.1f * 0.005f;
    Axis edges = {
        m3MaxF(faceA.separation, faceB.separation) + tolerance, {0.0f, 1.0f, 0.0f}, false};
    for (int32_t ib = 0; ib < b->hull->edgeCount; ib += 2)
    {
        for (int32_t ia = 0; ia < a->hull->edgeCount; ia += 2)
        {
            TryPair(a, b, &a->hull->edges[ia], &b->hull->edges[ib], &edges);
        }
    }
    if (edges.edges)
    {
        return edges;
    }
    return faceB.separation <= faceA.separation + tolerance ? faceA : faceB;
}

// A drum of an even number of corners, or random points.
static void LayPoints(m3Vec3* points, int32_t count, bool drum, uint32_t* state)
{
    int32_t sides = count / 2;
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t side = k / 2;
        float angle = 6.2831853f * (float)side / (float)sides;
        points[k] = drum ? (m3Vec3){cosf(angle), k % 2 != 0 ? 0.5f : -0.5f, sinf(angle)}
                         : (m3Vec3){Between(state, -1.0f, 1.0f), Between(state, -1.0f, 1.0f),
                                    Between(state, -1.0f, 1.0f)};
    }
}

// A splinter or a flake of five corners, whose faces may all lie steep to the
// axis of two of its edges.
static void LayShard(m3Vec3 points[5], uint32_t* state)
{
    m3Vec3 size = {1.0f, Between(state, 0.05f, 0.3f), Between(state, 0.05f, 1.0f)};
    for (int32_t k = 0; k < 5; ++k)
    {
        points[k] =
            (m3Vec3){size.x * Between(state, -1.0f, 1.0f), size.y * Between(state, -1.0f, 1.0f),
                     size.z * Between(state, -1.0f, 1.0f)};
    }
}

// Boxes, drums of 8 to 64 corners, a tetrahedron, hulls of more random points
// and shards.
static void MakeHulls(m3HullData hulls[k_hulls], uint32_t* state)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t i = 0; i < k_hulls; ++i)
    {
        m3ShapeId shape;
        if (i >= k_hulls - k_shards)
        {
            m3Vec3 points[5];
            LayShard(points, state);
            CHECK(m3CreateHullShape(world, body, &sd, points, 5, &shape) == m3_success,
                  "a shard is made");
        }
        else if (i % 3 == 0)
        {
            m3Vec3 half = {Between(state, 0.2f, 1.0f), Between(state, 0.2f, 1.0f),
                           Between(state, 0.2f, 1.0f)};
            shape = NewBoxShape(world, body, &sd, half);
        }
        else
        {
            m3Vec3 points[64];
            int32_t count = i % 3 == 1 ? 8 * (1 + i / 3) : (i == 2 ? 4 : 8 + i);
            LayPoints(points, count, i % 3 == 1, state);
            CHECK(m3CreateHullShape(world, body, &sd, points, count, &shape) == m3_success,
                  "a hull is made");
        }
        hulls[i] = *m3ShapeHull(world, (int32_t)shape.index1 - 1);
    }
    m3DestroyWorld(world);
}

// How far a point of a hull's own frame lies outside it.
static float Outside(const m3HullData* hull, m3Vec3 at)
{
    float most = -FLT_MAX;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        most = m3MaxF(most, m3Dot3(hull->faceNormals[f], at) - hull->faceOffsets[f]);
    }
    return most;
}

// The contact along the axis of two edges: the edges give the first point, and
// the faces across the axis the others. Both ends of each lie on the hulls,
// none is deeper than the edges and none is at their place again. In hulls that
// overlap the ends are as far apart as the point says; before that the edges'
// lines may meet past their ends.
M3_NODISCARD static bool EdgeContactIsSound(const m3HullData* a, const m3HullData* b, m3Quat q,
                                            m3Vec3 p, const m3Manifold* m)
{
    const float slack = 1.0e-4f;
    bool sound = true;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        const m3ManifoldPoint* point = &m->points[k];
        m3Vec3 apart = m3Sub3(point->anchorB, point->anchorA);
        m3Vec3 onB = m3RotateVec3((m3Quat){-q.x, -q.y, -q.z, q.w}, m3Sub3(point->anchorB, p));
        sound = sound && Outside(a, point->anchorA) < slack && Outside(b, onB) < slack &&
                (m->points[0].separation >= 0.0f ||
                 m3Length3(m3Sub3(apart, m3MulSV3(point->separation, m->normal))) < slack) &&
                point->separation >= m->points[0].separation;
        m3Vec3 off = m3Sub3(point->anchorA, m->points[0].anchorA);
        sound = sound && (k == 0 || m3Length3(off) > 1.0e-5f); // no spot is held twice
    }
    return sound;
}

// A turn about the upright axis, a small tilt, any turn, or none.
static m3Quat TurnOf(int32_t kind, uint32_t* state)
{
    float tilt = kind % 4 == 0 ? 0.0f : (kind % 4 == 2 ? 1.0e-3f : 1.0f);
    m3Quat q = {tilt * Between(state, -1.0f, 1.0f), Between(state, -1.0f, 1.0f),
                tilt * Between(state, -1.0f, 1.0f), 1.0f};
    if (kind % 4 == 1)
    {
        q.x = 0.0f;
        q.z = 0.0f;
    }
    q.y = kind % 4 == 0 ? 0.0f : q.y;
    return m3NormalizeQuat(q);
}

static void TestTheAxisIsTheOneByOnes(void)
{
    static m3HullData hulls[k_hulls];
    uint32_t state = 20261225u;
    MakeHulls(hulls, &state);
    int32_t wrong = 0;
    int32_t more = 0;
    int32_t seen[3] = {0, 0, 0}; // apart, by a face, by edges
    for (int32_t i = 0; i < k_pairs; ++i)
    {
        const m3HullData* a = &hulls[(int32_t)(Share(&state) * (double)k_hulls)];
        const m3HullData* b = &hulls[(int32_t)(Share(&state) * (double)k_hulls)];
        m3Quat q = TurnOf(i, &state);
        m3Vec3 p = {Between(&state, -1.5f, 1.5f), Between(&state, -1.5f, 1.5f),
                    Between(&state, -1.5f, 1.5f)};
        static Posed posedA;
        static Posed posedB;
        Pose(&posedA, a, m3MakeIdentityQuat(), (m3Vec3){0.0f, 0.0f, 0.0f});
        if (i % 3 == 0) // resting on top, a little in or out
        {
            Pose(&posedB, b, q, (m3Vec3){0.0f, 0.0f, 0.0f});
            m3Vec3 up = {0.0f, 1.0f, 0.0f};
            p.y = Between(&state, -0.01f, 0.01f) - LeastAlong(&posedB, up, 0.0f) -
                  LeastAlong(&posedA, m3Neg3(up), 0.0f);
        }
        Pose(&posedB, b, q, p);
        Axis axis = OneByOne(&posedA, &posedB);
        m3Manifold m = m3CollideHulls(a, b, q, p, M3_SPECULATIVE_DISTANCE);
        if (m.pointCount == 0)
        {
            // Apart, or a face whose clipped points all lie too high.
            seen[0] += 1;
            wrong += axis.edges && axis.separation <= M3_SPECULATIVE_DISTANCE ? 1 : 0;
            continue;
        }
        seen[axis.edges ? 2 : 1] += 1;
        bool same = SameBits(m.normal.x, axis.normal.x) && SameBits(m.normal.y, axis.normal.y) &&
                    SameBits(m.normal.z, axis.normal.z);
        same = same && (!axis.edges || SameBits(m.points[0].separation, axis.separation));
        same = same && (!axis.edges || EdgeContactIsSound(a, b, q, p, &m));
        more += axis.edges && m.pointCount > 1 ? 1 : 0;
        wrong += same && axis.separation <= M3_SPECULATIVE_DISTANCE ? 0 : 1;
    }
    CHECK(wrong == 0, "the search four at a time picks the axis one by one picks");
    CHECK(seen[0] > 1000 && seen[1] > 1000 && seen[2] > 1000, "and has seen every kind");
    CHECK(more > seen[2] / 2, "faces that are deep in hold at more than the edges' point");
}

// Two boxes are looked at along their axes before the full test, which then leaves out what
// cannot win. The contact is the same to the bit: for boxes of any size that lie on each other,
// stand beside each other or cross at an edge, near to square or not, for a box that was made
// as a hull of its corners, turned in its own frame, and for blocks of a level that are shapes of
// one body, kilometers from its origin.
static void TestBoxesAreTestedAlike(void)
{
    enum
    {
        BOXES = 18,
        PAIRS = 90000
    };
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    uint32_t state = 20270101u;
    int32_t shapes[BOXES];
    m3Vec3 halves[BOXES];
    m3Vec3 centers[BOXES];
    const m3Vec3 off[3] = {{1000.0f, 0.0f, 1000.0f}, {4000.0f, 1.0f, 0.0f}, {0.0f, 2.0f, 4000.0f}};
    for (int32_t i = 0; i < BOXES; ++i)
    {
        float size = i == 0 ? 50.0f : Between(&state, 0.02f, 1.5f);
        m3Vec3 half = {size, size * Between(&state, 0.05f, 1.0f),
                       size * Between(&state, 0.3f, 1.0f)};
        bool away = i >= 12;
        if (away) // in sixteenths, which are still there at 4 km
        {
            half = (m3Vec3){0.25f * (float)(i - 11), 0.5f, 0.0625f * (float)i};
        }
        bool points = i % 3 == 2 || away;
        centers[i] = away ? off[i % 3] : (m3Vec3){points ? 0.2f : 0.0f, 0.0f, 0.0f};
        m3Vec3 corners[8];
        m3Quat turn = away ? m3MakeIdentityQuat() : TurnOf(3, &state);
        for (int32_t k = 0; k < 8; ++k)
        {
            m3Vec3 corner = {(k & 1) != 0 ? half.x : -half.x, (k & 2) != 0 ? half.y : -half.y,
                             (k & 4) != 0 ? half.z : -half.z};
            corners[k] = m3Add3(m3RotateVec3(turn, corner), centers[i]);
        }
        m3ShapeId shape;
        CHECK((points ? m3CreateHullShape(world, body, &sd, corners, 8, &shape)
                      : m3CreateBoxShape(world, body, &sd, half, &shape)) == m3_success,
              "a box is made");
        shapes[i] = (int32_t)shape.index1 - 1;
        halves[i] = half;
        CHECK(world->hulls.hullBoxes[world->shapes.shapeHullIndex[shapes[i]]].isBox != 0,
              "and known for one");
    }
    int32_t wrong = 0;
    int32_t seen[3] = {0, 0, 0}; // apart, by a face, by edges
    for (int32_t i = 0; i < PAIRS; ++i)
    {
        int32_t a = (int32_t)(Share(&state) * (double)BOXES);
        int32_t b = (int32_t)(Share(&state) * (double)BOXES);
        float reach = i % 2 == 0 ? M3_SPECULATIVE_DISTANCE : 0.002f;
        m3Quat q = TurnOf(i, &state);
        m3Vec3 room = m3Add3(halves[a], halves[b]);
        m3Vec3 p = {Between(&state, -1.1f, 1.1f) * room.x, Between(&state, -1.1f, 1.1f) * room.y,
                    Between(&state, -1.1f, 1.1f) * room.z};
        p.y = i % 3 == 0 ? room.y + Between(&state, -0.02f, 0.03f) : p.y;
        p.x = i % 3 == 1 ? room.x + Between(&state, -0.02f, 0.03f) : p.x;
        p = m3Sub3(m3Add3(p, centers[a]), m3RotateVec3(q, centers[b]));
        m3Manifold m = m3CollideShapeHulls(world, shapes[a], shapes[b], q, p, reach);
        m3Manifold full = m3CollideHulls(m3ShapeHull(world, shapes[a]),
                                         m3ShapeHull(world, shapes[b]), q, p, reach);
        seen[full.pointCount == 0 ? 0 : full.points[0].id >= M3_POINT_OF_EDGES ? 2 : 1] += 1;
        // A manifold is padding-free, so the same bytes are the same bits.
        // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison)
        wrong += memcmp(&m, &full, sizeof(m)) == 0 ? 0 : 1;
    }
    CHECK(wrong == 0, "the contact of two boxes is that of two hulls");
    CHECK(seen[0] > 5000 && seen[1] > 5000 && seen[2] > 1000, "and has seen every kind");
    m3DestroyWorld(world);
}

// Two blades that cross edge on edge, from as thin as 2 degrees to as blunt as a
// roof. The faces of the thin ones lie all but along the axis: a point carried
// along it to such a face would land far away.
static void TestCrossedBlades(void)
{
    static const float degrees[7] = {2.0f, 10.0f, 22.0f, 25.0f, 45.0f, 90.0f, 150.0f};
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t i = 0; i < 7; ++i)
    {
        float half = tanf(degrees[i] * M3_PI / 360.0f);
        m3Vec3 points[6];
        for (int32_t k = 0; k < 2; ++k)
        {
            float x = k == 0 ? -1.0f : 1.0f;
            points[3 * k] = (m3Vec3){x, 1.0f, 0.0f}; // the edge
            points[3 * k + 1] = (m3Vec3){x, 0.0f, -half};
            points[3 * k + 2] = (m3Vec3){x, 0.0f, half};
        }
        m3ShapeId shape;
        CHECK(m3CreateHullShape(world, body, &sd, points, 6, &shape) == m3_success,
              "a blade is made");
        const m3HullData* blade = m3ShapeHull(world, (int32_t)shape.index1 - 1);
        // Upside down, and a quarter about the upright axis.
        m3Quat q = {0.70710678f, 0.0f, 0.70710678f, 0.0f};
        float deep = 0.2f * half;
        m3Vec3 p = {0.0f, 2.0f - deep, 0.0f};
        m3Manifold m = m3CollideHulls(blade, blade, q, p, M3_SPECULATIVE_DISTANCE);
        CHECK(m.pointCount >= 1 && m.normal.y > 0.9999f, "crossed blades meet at their edges");
        CHECK(fabsf(m.points[0].separation + deep) < 1.0e-4f, "as deep as they cross");
        CHECK(EdgeContactIsSound(blade, blade, q, p, &m), "and hold on both of them");
        // Their faces lie alike to the axis. A hair's turn about either edge sets one blade
        // squarer to it than the other, and A's face stays the one that the points are named by.
        m3Quat aboutA = m3MulQuat((m3Quat){0.001f, 0.0f, 0.0f, 1.0f}, q);
        m3Quat aboutB = m3MulQuat((m3Quat){0.0f, 0.0f, 0.001f, 1.0f}, q);
        m = m3CollideHulls(blade, blade, aboutA, p, M3_SPECULATIVE_DISTANCE);
        m3Manifold other = m3CollideHulls(blade, blade, aboutB, p, M3_SPECULATIVE_DISTANCE);
        int32_t byB = 0;
        for (int32_t k = 1; k < 4; ++k)
        {
            byB += ((m.points[k].id | other.points[k].id) & 0x8000u) != 0 ? 1 : 0;
        }
        CHECK(byB == 0, "the points of blades that are alike are named by A's face");
        CHECK(i < 6 || (m.pointCount == 4 && other.pointCount == 4), "blunt blades hold at four");
    }
    m3DestroyWorld(world);
}

static void TestLaneMask(void)
{
    int32_t wrong = 0;
    for (int32_t bits = 0; bits < 16; ++bits)
    {
        float lanes[4];
        for (int32_t i = 0; i < 4; ++i)
        {
            lanes[i] = (bits >> i & 1) != 0 ? 1.0f : -1.0f;
        }
        wrong += m3F4LaneMask(m3F4GT(m3F4Load(lanes), m3F4Zero())) != bits ? 1 : 0;
    }
    CHECK(wrong == 0, "bit i of a mask stands for lane i");
}

int main(void)
{
    TestLaneMask();
    TestTheAxisIsTheOneByOnes();
    TestCrossedBlades();
    TestBoxesAreTestedAlike();
    if (s_failures == 0)
    {
        printf("test_hullsat: all checks passed\n");
        return 0;
    }
    return 1;
}
