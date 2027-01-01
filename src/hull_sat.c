// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Hull versus hull: the separating axis test between convex polyhedra,
// then the contact of the axis that wins. The axes are the face normals of
// both hulls, and the cross products of edge pairs that form a face of the
// Minkowski difference. An edge pair qualifies when the arcs its two
// adjacent face normals trace on the unit sphere cross (Gregorius, "The
// Separating Axis Test between Convex Polyhedra", GDC 2013), which leaves
// only the pairs that can touch. All work happens in A's frame.
//
// The two searches test four corners, or four of A's edges, at a time. A lane
// does the operations of the scalar code in its order and picks go to the
// lowest index, so the winner has the bits a search one by one gives it.
//
// The narrow phase may run on a thread with little stack, so each large buffer
// lives in a function of its own that is not inlined: no two of them are there
// at a time but for the clipped polygon and what is made from it.
//
// Altered from Box3D's convex_manifold.c.
// Theirs: the order of the tests, that a face is preferred by a margin, and how the other
// face is clipped.
// Ours: the lanes, the ids of the points and the code.
// Their license is in LICENSES/MIT-box3d.txt.

#include "fpenv.h"
#include "hull_box.h"
#include "manifold.h"
#include "simd.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

// Room for a count of things rounded up to whole registers.
#define M3_QUADS(count) (((count) + 3) / 4 * 4)

// Four vectors, a lane each.
typedef struct V4
{
    m3f4 x;
    m3f4 y;
    m3f4 z;
} V4;

static inline V4 Splat(m3Vec3 v)
{
    return (V4){m3F4Set1(v.x), m3F4Set1(v.y), m3F4Set1(v.z)};
}

static inline V4 Add4(V4 a, V4 b)
{
    return (V4){m3F4Add(a.x, b.x), m3F4Add(a.y, b.y), m3F4Add(a.z, b.z)};
}

static inline V4 Sub4(V4 a, V4 b)
{
    return (V4){m3F4Sub(a.x, b.x), m3F4Sub(a.y, b.y), m3F4Sub(a.z, b.z)};
}

static inline V4 Scale4(m3f4 s, V4 v)
{
    return (V4){m3F4Mul(s, v.x), m3F4Mul(s, v.y), m3F4Mul(s, v.z)};
}

static inline m3f4 Dot4(V4 a, V4 b)
{
    return m3F4Add(m3F4Add(m3F4Mul(a.x, b.x), m3F4Mul(a.y, b.y)), m3F4Mul(a.z, b.z));
}

static inline V4 Cross4(V4 a, V4 b)
{
    return (V4){m3F4Sub(m3F4Mul(a.y, b.z), m3F4Mul(a.z, b.y)),
                m3F4Sub(m3F4Mul(a.z, b.x), m3F4Mul(a.x, b.z)),
                m3F4Sub(m3F4Mul(a.x, b.y), m3F4Mul(a.y, b.x))};
}

// m3RotateVec3 in every lane.
static inline V4 Rotate4(m3Quat q, V4 v)
{
    V4 u = Splat((m3Vec3){q.x, q.y, q.z});
    V4 t = Scale4(m3F4Set1(2.0f), Cross4(u, v));
    return Add4(Add4(v, Scale4(m3F4Set1(q.w), t)), Cross4(u, t));
}

// Vectors as three columns.
#define M3_COLUMNS(name, count)                                                                    \
    float name##X[M3_QUADS(count)];                                                                \
    float name##Y[M3_QUADS(count)];                                                                \
    float name##Z[M3_QUADS(count)]

#define M3_LOAD4(from, name, k)                                                                    \
    ((V4){m3F4Load(&(from)->name##X[k]), m3F4Load(&(from)->name##Y[k]),                            \
          m3F4Load(&(from)->name##Z[k])})

#define M3_STORE4(to, name, k, v)                                                                  \
    (m3F4Store(&(to)->name##X[k], (v).x), m3F4Store(&(to)->name##Y[k], (v).y),                     \
     m3F4Store(&(to)->name##Z[k], (v).z))

// A hull placed in A's frame. The last register of a column repeats the last
// one it holds.
typedef struct PosedHull
{
    const m3HullData* hull;
    M3_COLUMNS(corner, M3_HULL_MAX_VERTS);
    M3_COLUMNS(normal, M3_HULL_MAX_FACES);
    float offsets[M3_QUADS(M3_HULL_MAX_FACES)];
} PosedHull;

static inline m3Vec3 Corner(const PosedHull* h, int32_t v)
{
    return (m3Vec3){h->cornerX[v], h->cornerY[v], h->cornerZ[v]};
}

static inline m3Vec3 Normal(const PosedHull* h, int32_t f)
{
    return (m3Vec3){h->normalX[f], h->normalY[f], h->normalZ[f]};
}

static inline V4 Gather4(const m3Vec3* v, int32_t k, int32_t count)
{
    int32_t last = count - 1;
    m3Vec3 a = v[k];
    m3Vec3 b = v[k + 1 < last ? k + 1 : last];
    m3Vec3 c = v[k + 2 < last ? k + 2 : last];
    m3Vec3 d = v[k + 3 < last ? k + 3 : last];
    return (V4){m3F4Set(a.x, b.x, c.x, d.x), m3F4Set(a.y, b.y, c.y, d.y),
                m3F4Set(a.z, b.z, c.z, d.z)};
}

// Not cleared: every read stays within the hull's counts and their last
// registers. A hull has corners and faces, so each loop runs.
static void PoseHull(PosedHull* out, const m3HullData* hull, m3Quat q, m3Vec3 p)
{
    M3_ASSERT(hull->vertexCount > 0 && hull->faceCount > 0);
    out->hull = hull;
    V4 at = Splat(p);
    int32_t k = 0;
    do
    {
        V4 corner = Add4(Rotate4(q, Gather4(hull->vertices, k, hull->vertexCount)), at);
        M3_STORE4(out, corner, k, corner);
        k += 4;
    } while (k < hull->vertexCount);
    k = 0;
    do
    {
        V4 normal = Rotate4(q, Gather4(hull->faceNormals, k, hull->faceCount));
        M3_STORE4(out, normal, k, normal);
        float offset[4];
        for (int32_t i = 0; i < 4; ++i)
        {
            offset[i] = k + i < hull->faceCount ? hull->faceOffsets[k + i] : 0.0f;
        }
        m3F4Store(&out->offsets[k], m3F4Add(m3F4Load(offset), Dot4(normal, at)));
        k += 4;
    } while (k < hull->faceCount);
}

typedef struct FaceAxis
{
    float separation;
    int32_t face;
} FaceAxis;

// The least height of the other hull's corners over a face of ref, or, once
// a corner lies no higher than most, a value no higher than that.
static float LeastHeight(const PosedHull* ref, int32_t face, const PosedHull* other, float most)
{
    V4 normal = Splat(Normal(ref, face));
    m3f4 offset = m3F4Set1(ref->offsets[face]);
    m3f4 bar = m3F4Set1(most);
    m3f4 least = m3F4Set1(FLT_MAX);
    for (int32_t k = 0; k < other->hull->vertexCount; k += 4)
    {
        m3f4 height = m3F4Sub(Dot4(normal, M3_LOAD4(other, corner, k)), offset);
        if (m3F4LaneMask(m3F4GT(height, bar)) != 15)
        {
            return most;
        }
        least = m3F4Min(least, height);
    }
    float lanes[4];
    m3F4Store(lanes, least);
    return m3MinF(m3MinF(lanes[0], lanes[1]), m3MinF(lanes[2], lanes[3]));
}

// The face of ref whose plane the other hull lies farthest above. A face the
// other hull clears by the reach settles the test.
static FaceAxis BestFace(const PosedHull* ref, const PosedHull* other, float reach)
{
    FaceAxis best = {-FLT_MAX, 0};
    for (int32_t f = 0; f < ref->hull->faceCount; ++f)
    {
        float least = LeastHeight(ref, f, other, best.separation);
        if (least > best.separation)
        {
            best = (FaceAxis){least, f};
            if (least > reach)
            {
                break;
            }
        }
    }
    return best;
}

typedef struct EdgeAxis
{
    float separation;
    int32_t edgeA; // even half-edge slots, one per undirected edge
    int32_t edgeB;
    m3Vec3 axis; // from A toward B
} EdgeAxis;

// How far the hulls are apart along the axis of two edges: as far as the
// edges, if all corners agree within the tolerance, else as far as the
// corners are. The cross product of long edges that are nearly parallel is
// mostly rounding: over a wide floor its axis misses the edges' other ends by
// centimeters, and the edges would call two hulls apart that lie on each
// other. What the corners say holds along any axis.
static float EdgesApart(const PosedHull* a, const PosedHull* b, m3Vec3 axis, float separation)
{
    const float tolerance = 0.1f * 0.005f;
    float mostA = -FLT_MAX;
    for (int32_t v = 0; v < a->hull->vertexCount; ++v)
    {
        mostA = m3MaxF(mostA, m3Dot3(axis, Corner(a, v)));
    }
    float leastB = FLT_MAX;
    for (int32_t v = 0; v < b->hull->vertexCount; ++v)
    {
        leastB = m3MinF(leastB, m3Dot3(axis, Corner(b, v)));
    }
    return leastB - mostA >= separation - tolerance ? separation : leastB - mostA;
}

// An edge of a hull: where it starts, where it goes, and the arc between the
// normals of its two faces.
typedef struct Edge
{
    m3Vec3 at;
    m3Vec3 along;
    m3Vec3 u;
    m3Vec3 v;
} Edge;

static Edge EdgeOf(const PosedHull* h, int32_t slot)
{
    const m3HullHalfEdge* half = &h->hull->edges[slot];
    Edge edge;
    edge.at = Corner(h, half[0].origin);
    edge.along = m3Sub3(Corner(h, half[1].origin), edge.at);
    edge.u = Normal(h, half[0].face);
    edge.v = Normal(h, half[1].face);
    return edge;
}

// A's edges as columns, with the normals of their arcs' great circles.
typedef struct EdgeColumns
{
    int32_t count;
    M3_COLUMNS(at, M3_HULL_MAX_HALF_EDGES / 2);
    M3_COLUMNS(along, M3_HULL_MAX_HALF_EDGES / 2);
    M3_COLUMNS(u, M3_HULL_MAX_HALF_EDGES / 2);
    M3_COLUMNS(v, M3_HULL_MAX_HALF_EDGES / 2);
    M3_COLUMNS(circle, M3_HULL_MAX_HALF_EDGES / 2);
} EdgeColumns;

static void LayEdges(const PosedHull* h, EdgeColumns* out)
{
    int32_t count = h->hull->edgeCount / 2;
    out->count = count;
    for (int32_t k = 0; k < count; k += 4)
    {
        m3Vec3 at[4];
        m3Vec3 along[4];
        m3Vec3 u[4];
        m3Vec3 v[4];
        for (int32_t i = 0; i < 4; ++i)
        {
            Edge edge = EdgeOf(h, 2 * (k + i < count ? k + i : count - 1));
            at[i] = edge.at;
            along[i] = edge.along;
            u[i] = edge.u;
            v[i] = edge.v;
        }
        V4 u4 = Gather4(u, 0, 4);
        V4 v4 = Gather4(v, 0, 4);
        V4 at4 = Gather4(at, 0, 4);
        V4 along4 = Gather4(along, 0, 4);
        V4 circle4 = Cross4(u4, v4);
        M3_STORE4(out, at, k, at4);
        M3_STORE4(out, along, k, along4);
        M3_STORE4(out, u, k, u4);
        M3_STORE4(out, v, k, v4);
        M3_STORE4(out, circle, k, circle4);
    }
}

// An edge of B, its arc negated, in every lane.
typedef struct Edge4
{
    V4 at;
    V4 along;
    V4 u;
    V4 v;
    V4 circle;
} Edge4;

// Which of A's edges k to k + 3 form an axis with an edge of B along which
// the edges are farther apart than most, a bit each. The arcs cross when each
// one's ends lie on opposite sides of the other's great circle and the two
// share a hemisphere.
static int32_t EdgesOver(const EdgeColumns* a, int32_t k, const Edge4* b, m3f4 most)
{
    const m3f4 zero = m3F4Zero();
    V4 circle = M3_LOAD4(a, circle, k);
    m3f4 b1 = Dot4(b->u, circle);
    m3f4 b2 = Dot4(b->v, circle);
    m3f4 cross = m3F4LT(m3F4Mul(b1, b2), zero);
    if (m3F4LaneMask(cross) == 0)
    {
        return 0; // most of the edges of two boxes
    }
    V4 u = M3_LOAD4(a, u, k);
    V4 v = M3_LOAD4(a, v, k);
    m3f4 a1 = Dot4(u, b->circle);
    m3f4 a2 = Dot4(v, b->circle);
    cross = m3F4And(m3F4And(cross, m3F4LT(m3F4Mul(a1, a2), zero)), m3F4GT(m3F4Mul(b1, a2), zero));
    if (m3F4LaneMask(cross) == 0)
    {
        return 0;
    }
    // Parallel edges give no axis. A length of zero makes the lane NaN, which
    // is over nothing; one all but zero is refused where the lane is taken up.
    V4 axis = Cross4(M3_LOAD4(a, along, k), b->along);
    m3f4 length = m3F4Sqrt(Dot4(axis, axis));
    axis = Scale4(m3F4Div(m3F4Set1(1.0f), length), axis);
    m3f4 apart = Dot4(axis, Sub4(b->at, M3_LOAD4(a, at, k)));
    apart = m3F4Select(m3F4LT(Dot4(axis, Add4(u, v)), zero), m3F4Neg(apart), apart);
    return m3F4LaneMask(m3F4And(cross, m3F4GT(apart, most)));
}

// Takes up the axis of two edges whose arcs cross, if it beats the best.
// Returns whether it is taken and settles the test, clearing the reach.
M3_NODISCARD static bool TryEdges(const PosedHull* a, const PosedHull* b, int32_t ia, int32_t ib,
                                  float reach, EdgeAxis* best)
{
    Edge edgeA = EdgeOf(a, ia);
    Edge edgeB = EdgeOf(b, ib);
    m3Vec3 axis = m3Cross3(edgeA.along, edgeB.along);
    float length = m3Length3(axis);
    if (length < 1.0e-6f)
    {
        return false; // parallel edges give no axis
    }
    // The Minkowski face normal lies on A's arc, which spans less than a half
    // circle, so it agrees with the arc's middle.
    axis = m3MulSV3(1.0f / length, axis);
    if (m3Dot3(axis, m3Add3(edgeA.u, edgeA.v)) < 0.0f)
    {
        axis = m3Neg3(axis);
    }
    float separation = m3Dot3(axis, m3Sub3(edgeB.at, edgeA.at));
    if (separation > best->separation)
    {
        separation = EdgesApart(a, b, axis, separation);
    }
    if (!(separation > best->separation))
    {
        return false;
    }
    *best = (EdgeAxis){separation, ia, ib, axis};
    return separation > reach;
}

// Which registers of a box's edges hold one that runs in a direction that is
// to be searched with an edge of the other box, a bit each.
static uint32_t QuadsOver(const m3BoxPair* boxes, int32_t edgeB, uint32_t over)
{
    uint32_t with = over >> boxes->b->direction[edgeB]; // bit 3 i for A's direction i
    uint32_t quads = 0;
    for (int32_t e = 0; e < M3_BOX_EDGES; ++e)
    {
        quads |= (with >> (3 * boxes->a->direction[e]) & 1u) << (e / 4);
    }
    return quads;
}

// The deepest separation over the edge pairs that form faces of the
// Minkowski difference A - B, whose arcs are A's (u, v) and B's negated
// (-u, -v), among those over the least one that counts. Each axis is the
// edges' cross product, turned outward. One that clears the reach
// settles the test.
//
// Of two boxes only the directions are searched that over names, and no pair
// outside them is over the least one: so the search ends where it ends over all.
static M3_NOINLINE EdgeAxis BestEdges(const PosedHull* a, const PosedHull* b, float least,
                                      float reach, const m3BoxPair* boxes, uint32_t over)
{
    EdgeAxis best = {least, -1, -1, {0.0f, 1.0f, 0.0f}};
    EdgeColumns edges;
    LayEdges(a, &edges);
    for (int32_t ib = 0; ib < b->hull->edgeCount; ib += 2)
    {
        uint32_t quads = boxes != NULL ? QuadsOver(boxes, ib / 2, over) : ~0u;
        if (quads == 0)
        {
            continue;
        }
        Edge edge = EdgeOf(b, ib);
        Edge4 edge4 = {Splat(edge.at), Splat(edge.along), Splat(m3Neg3(edge.u)),
                       Splat(m3Neg3(edge.v)), Splat(m3Cross3(m3Neg3(edge.u), m3Neg3(edge.v)))};
        for (int32_t k = 0; k < edges.count; k += 4)
        {
            if (boxes != NULL && (quads >> (k / 4) & 1u) == 0)
            {
                continue;
            }
            int32_t lanes = EdgesOver(&edges, k, &edge4, m3F4Set1(best.separation));
            for (int32_t i = 0; lanes != 0 && i < 4 && k + i < edges.count; ++i)
            {
                if ((lanes >> i & 1) != 0 && TryEdges(a, b, 2 * (k + i), ib, reach, &best))
                {
                    return best;
                }
            }
        }
    }
    return best;
}

// Feature ids. A face contact point names the reference side, the
// reference face and the incident vertex it came from, or, for a point
// cut by a side plane, that side and the incident vertex; an edge
// contact names both edges.
#define M3_ID_REF_B   0x8000u
#define M3_ID_CLIPPED 0x4000u

static m3Manifold EdgeContact(const PosedHull* a, const PosedHull* b, const EdgeAxis* best)
{
    Edge edgeA = EdgeOf(a, best->edgeA);
    Edge edgeB = EdgeOf(b, best->edgeB);
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));
    manifold.normal = best->axis;
    manifold.pointCount = 1;
    m3ClosestOnSegments(edgeA.at, edgeA.along, edgeB.at, edgeB.along, &manifold.points[0].anchorA,
                        &manifold.points[0].anchorB);
    manifold.points[0].separation = best->separation;
    manifold.points[0].id =
        (uint16_t)(M3_POINT_OF_EDGES | ((((uint32_t)best->edgeA >> 1) & 0x3Fu) << 7) |
                   (((uint32_t)best->edgeB >> 1) & 0x7Fu));
    return manifold;
}

typedef struct ClipPoint
{
    m3Vec3 p;
    uint16_t id;
} ClipPoint;

// Cuts a polygon by a plane whose far side goes, and returns how many points
// are left. cut is the id of a point on the plane, but for its corner.
static int32_t ClipByPlane(const ClipPoint* in, int32_t count, m3Vec3 side, float offset,
                           uint32_t cut, ClipPoint* out)
{
    int32_t kept = 0;
    float first = m3Dot3(side, in[0].p) - offset;
    float here = first;
    for (int32_t k = 0; k < count; ++k)
    {
        const ClipPoint* next = k + 1 < count ? &in[k + 1] : &in[0];
        float there = k + 1 < count ? m3Dot3(side, next->p) - offset : first;
        if (here <= 0.0f)
        {
            out[kept++] = in[k];
        }
        if (here * there < 0.0f)
        {
            float t = here / (here - there);
            out[kept].p = m3Add3(m3MulSV3(1.0f - t, in[k].p), m3MulSV3(t, next->p));
            out[kept].id = (uint16_t)(cut | (in[k].id & 0x7Fu));
            kept += 1;
        }
        here = there;
    }
    return kept;
}

// Clips the incident face's polygon to the reference face's side planes
// (Sutherland and Hodgman), one plane per reference edge, each of which runs
// along the way the points are pushed: so what is left lies over the face that
// way. Returns the point count.
static M3_NOINLINE int32_t ClipIncident(const PosedHull* ref, int32_t refFace, m3Vec3 along,
                                        const PosedHull* inc, int32_t incFace, uint32_t refFlag,
                                        ClipPoint* poly)
{
    const m3HullData* ri = ref->hull;
    const m3HullData* ii = inc->hull;
    int32_t count = ii->faceVertCounts[incFace];
    for (int32_t k = 0; k < count; ++k)
    {
        uint8_t v = ii->faceIndices[ii->faceVertStart[incFace] + k];
        poly[k] = (ClipPoint){Corner(inc, v), (uint16_t)(refFlag | ((uint32_t)refFace << 7) | v)};
    }
    int32_t n = ri->faceVertCounts[refFace];
    const uint8_t* loop = &ri->faceIndices[ri->faceVertStart[refFace]];
    ClipPoint other[M3_HULL_MAX_FACE_INDICES];
    ClipPoint* from = poly;
    ClipPoint* to = other;
    for (int32_t e = 0; e < n && count > 0; ++e)
    {
        m3Vec3 v1 = Corner(ref, loop[e]);
        m3Vec3 v2 = Corner(ref, loop[e + 1 < n ? e + 1 : 0]);
        m3Vec3 side = m3Cross3(m3Normalize3(m3Sub3(v2, v1)), along); // outward
        uint32_t cut = refFlag | M3_ID_CLIPPED | ((uint32_t)(e & 0x3F) << 7);
        count = ClipByPlane(from, count, side, m3Dot3(side, v1), cut, to);
        ClipPoint* clipped = to;
        to = from;
        from = clipped;
    }
    if (from != poly)
    {
        memcpy(poly, from, (size_t)count * sizeof(ClipPoint));
    }
    return count;
}

// The face of a hull most opposed to a normal, the first of equals.
static int32_t MostOpposed(const PosedHull* h, m3Vec3 normal)
{
    int32_t face = 0;
    float least = m3Dot3(Normal(h, 0), normal);
    for (int32_t f = 1; f < h->hull->faceCount; ++f)
    {
        float along = m3Dot3(Normal(h, f), normal);
        face = along < least ? f : face;
        least = along < least ? along : least;
    }
    return face;
}

// The face a polygon was clipped to, and the way its points are pushed off it:
// along its normal, or along the axis of two edges that slants to it.
typedef struct Reference
{
    m3Vec3 normal;
    float offset;
    m3Vec3 along; // from this hull to the other
    float slant;  // of along to the normal, a cosine
    bool isA;
} Reference;

// How near two edges' point a corner of the polygon is that point, squared. The
// polygon has a corner where the edges cross, and a spot held twice would push
// and rub twice.
static float AtTheEdges(const ClipPoint* poly, int32_t count, m3Vec3 edges)
{
    const float share = 0.02f; // of the way to the furthest corner
    float furthest2 = 0.0f;
    for (int32_t k = 0; k < count; ++k)
    {
        m3Vec3 d = m3Sub3(poly[k].p, edges);
        furthest2 = m3MaxF(furthest2, m3Dot3(d, d));
    }
    return share * share * furthest2;
}

// The points of a clipped polygon within the reach, and the one of two edges
// if there is one, spread to four, laid on both surfaces.
static M3_NOINLINE m3Manifold ContactOfPolygon(const ClipPoint* poly, int32_t count,
                                               const Reference* ref, const m3ManifoldPoint* edge,
                                               float reach)
{
    m3Vec3 points[M3_HULL_MAX_FACE_INDICES + 1];
    float depth[M3_HULL_MAX_FACE_INDICES + 1];
    uint16_t ids[M3_HULL_MAX_FACE_INDICES + 1];
    int32_t n = 0;
    float least = -FLT_MAX;
    float same2 = -1.0f; // no corner is as near as that
    m3Vec3 crossing = {0.0f, 0.0f, 0.0f};
    if (edge != NULL)
    {
        crossing = ref->isA ? edge->anchorB : edge->anchorA;
        points[n] = crossing;
        depth[n] = edge->separation;
        ids[n++] = edge->id;
        least = edge->separation; // nothing is deeper along the edges' axis
        same2 = AtTheEdges(poly, count, crossing);
    }
    for (int32_t k = 0; k < count; ++k)
    {
        float sep = (m3Dot3(ref->normal, poly[k].p) - ref->offset) / ref->slant;
        m3Vec3 d = m3Sub3(poly[k].p, crossing);
        if (sep < reach && m3Dot3(d, d) > same2)
        {
            points[n] = poly[k].p;
            depth[n] = m3MaxF(sep, least);
            ids[n++] = poly[k].id;
        }
    }
    int32_t kept[M3_MANIFOLD_MAX_POINTS];
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));
    manifold.pointCount = m3ReduceContactPoints(points, depth, n, ref->along, kept);
    manifold.normal = ref->isA ? ref->along : m3Neg3(ref->along);
    for (int32_t k = 0; k < manifold.pointCount; ++k)
    {
        int32_t c = kept[k];
        m3Vec3 onInc = points[c];
        m3Vec3 onRef = m3Sub3(onInc, m3MulSV3(depth[c], ref->along));
        manifold.points[k].anchorA = ref->isA ? onRef : onInc;
        manifold.points[k].anchorB = ref->isA ? onInc : onRef;
        manifold.points[k].separation = depth[c];
        manifold.points[k].id = ids[c];
        if (edge != NULL && c == 0)
        {
            // Edges that do not touch yet may be nearest beside the axis: each
            // end stays on its hull.
            manifold.points[k].anchorA = edge->anchorA;
            manifold.points[k].anchorB = edge->anchorB;
        }
    }
    return manifold;
}

// A face contact: the other hull's face most opposed to the reference normal,
// clipped to the reference face.
static M3_NOINLINE m3Manifold FaceContact(const PosedHull* a, const PosedHull* b, bool refIsA,
                                          int32_t refFace, float reach)
{
    const PosedHull* ref = refIsA ? a : b;
    const PosedHull* inc = refIsA ? b : a;
    m3Vec3 refN = Normal(ref, refFace);
    ClipPoint poly[M3_HULL_MAX_FACE_INDICES];
    int32_t count = ClipIncident(ref, refFace, refN, inc, MostOpposed(inc, refN),
                                 refIsA ? 0u : M3_ID_REF_B, poly);
    Reference along = {refN, ref->offsets[refFace], refN, 1.0f, refIsA};
    return ContactOfPolygon(poly, count, &along, NULL, reach);
}

// The contact along the axis of two edges. The edges hold at one point, about
// which bodies that are deep in would turn further into each other. So the
// faces that lie across the axis are clipped as in a face contact, and their
// points count along the axis. The reference is A's face, unless B's lies
// clearly squarer to it.
static M3_NOINLINE m3Manifold EdgeAxisContact(const PosedHull* a, const PosedHull* b,
                                              const EdgeAxis* best, float reach)
{
    const float leastSlant = 0.2f; // flatter faces are beside the axis, not across it
    const float alike = 0.01f;     // A's face unless B's is clearly better, so that ids stay
    m3Manifold edges = EdgeContact(a, b, best);
    int32_t faceA = MostOpposed(a, m3Neg3(best->axis));
    int32_t faceB = MostOpposed(b, best->axis);
    float slantA = m3Dot3(Normal(a, faceA), best->axis);
    float slantB = -m3Dot3(Normal(b, faceB), best->axis);
    bool refIsA = slantA >= slantB - alike;
    float slant = refIsA ? slantA : slantB;
    if (slant < leastSlant)
    {
        return edges;
    }
    const PosedHull* ref = refIsA ? a : b;
    int32_t refFace = refIsA ? faceA : faceB;
    m3Vec3 out = refIsA ? best->axis : m3Neg3(best->axis);
    ClipPoint poly[M3_HULL_MAX_FACE_INDICES];
    int32_t count = ClipIncident(ref, refFace, out, refIsA ? b : a, refIsA ? faceB : faceA,
                                 refIsA ? 0u : M3_ID_REF_B, poly);
    Reference along = {Normal(ref, refFace), ref->offsets[refFace], out, slant, refIsA};
    return ContactOfPolygon(poly, count, &along, &edges.points[0], reach);
}

// The whole test, with what two boxes were told before it, or NULL.
static m3Manifold Collide(const m3HullData* hullA, const m3HullData* hullB, m3Quat q, m3Vec3 p,
                          float reach, const m3BoxPair* boxes)
{
    m3Manifold empty;
    memset(&empty, 0, sizeof(empty));
    PosedHull a;
    PosedHull b;
    PoseHull(&a, hullA, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}, (m3Vec3){0.0f, 0.0f, 0.0f});
    PoseHull(&b, hullB, q, p);
    FaceAxis faceA = BestFace(&a, &b, reach);
    if (faceA.separation > reach)
    {
        return empty;
    }
    FaceAxis faceB = BestFace(&b, &a, reach);
    if (faceB.separation > reach)
    {
        return empty;
    }
    // An edge axis wins only when clearly shallower than both faces, and B's
    // face only when clearly shallower than A's, so a resting pair keeps its
    // features from step to step.
    const float tolerance = 0.1f * 0.005f;
    float faceBest = m3MaxF(faceA.separation, faceB.separation);
    uint32_t over = boxes != NULL ? m3BoxEdgesOver(boxes, faceBest + tolerance) : ~0u;
    EdgeAxis edge = {0.0f, -1, -1, {0.0f, 1.0f, 0.0f}};
    if (over != 0)
    {
        edge = BestEdges(&a, &b, faceBest + tolerance, reach, boxes, over);
    }
    if (edge.edgeA >= 0)
    {
        return edge.separation > reach ? empty : EdgeAxisContact(&a, &b, &edge, reach);
    }
    bool refIsA = faceB.separation <= faceA.separation + tolerance;
    return FaceContact(&a, &b, refIsA, refIsA ? faceA.face : faceB.face, reach);
}

m3Manifold m3CollideHulls(const m3HullData* hullA, const m3HullData* hullB, m3Quat q, m3Vec3 p,
                          float reach)
{
    return Collide(hullA, hullB, q, p, reach, NULL);
}

m3Manifold m3CollideShapeHulls(const m3World* world, int32_t shapeA, int32_t shapeB, m3Quat q,
                               m3Vec3 p, float reach)
{
    const m3HullBox* boxA = &world->hulls.hullBoxes[world->shapes.shapeHullIndex[shapeA]];
    const m3HullBox* boxB = &world->hulls.hullBoxes[world->shapes.shapeHullIndex[shapeB]];
    bool boxes = boxA->isBox != 0 && boxB->isBox != 0;
    m3BoxPair pair;
    if (boxes && m3PlaceBoxes(boxA, boxB, q, p, &pair) > reach + pair.margin)
    {
        m3Manifold empty;
        memset(&empty, 0, sizeof(empty));
        return empty;
    }
    return Collide(m3ShapeHull(world, shapeA), m3ShapeHull(world, shapeB), q, p, reach,
                   boxes ? &pair : NULL);
}
