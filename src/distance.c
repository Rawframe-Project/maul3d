// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box3D)
// Dirk Gregorius contributed portions of Box3D's code
//
// Convex distance and time of impact. Every convex shape is a point set
// plus a radius, so one distance kernel serves spheres, capsules, hulls
// and triangles, and one time of impact serves every pair.
//
// Distance is Gilbert, Johnson and Keerthi's algorithm over the core
// point sets, in A's frame with B placed by a relative pose. A simplex of
// up to four points of the Minkowski difference is reduced to its
// feature nearest the origin, a point, an edge, a face or the enclosing
// tetrahedron, and grown by the support point opposite the nearest
// point, until the gain falls under a relative tolerance (van den
// Bergen's stopping rule) or a support point repeats.
//
// Time of impact is conservative advancement (Mirtich): the gap between
// the cores shrinks no faster than the relative speed of the centers
// along the normal plus each body's angular speed times its reach, so
// advancing by the gap over that bound never passes the first contact.
//
// Altered from Box3D's distance.c.
// Theirs: what the queries take and return, how a sweep moves, and the distance a time of
// impact stops at.
// Ours: the algorithms: the simplex, the advance and the ray cast.
// Their license is in LICENSES/MIT-box3d.txt.

#include "distance.h"

#include <float.h>
#include <string.h>

typedef struct Vertex
{
    m3Vec3 a;      // support point of A, frame A
    m3Vec3 b;      // support point of B, frame A
    m3Vec3 w;      // b - a
    double weight; // barycentric weight in the nearest point
    int32_t ia;
    int32_t ib;
} Vertex;

typedef struct Simplex
{
    Vertex v[4];
    int32_t count;
} Simplex;

static int32_t Support(const m3DistanceProxy* proxy, m3Vec3 d)
{
    int32_t best = 0;
    float bestDot = m3Dot3(proxy->points[0], d);
    for (int32_t i = 1; i < proxy->count; ++i)
    {
        float dot = m3Dot3(proxy->points[i], d);
        if (dot > bestDot)
        {
            best = i;
            bestDot = dot;
        }
    }
    return best;
}

static Vertex MakeVertex(const m3DistanceInput* in, int32_t ia, int32_t ib)
{
    Vertex v;
    v.a = in->proxyA.points[ia];
    v.b = m3Add3(m3RotateVec3(in->q, in->proxyB.points[ib]), in->p);
    v.w = m3Sub3(v.b, v.a);
    v.weight = 1.0;
    v.ia = ia;
    v.ib = ib;
    return v;
}

// The points of a simplex may lie a hundred meters apart and the origin a centimeter from it.
// Worked out in float, the way to it leans by that ratio and the search ends at the wrong
// face, up to centimeters off. So the points stay float and what is made of them is double.
static m3Pos3 Wide(m3Vec3 v)
{
    return (m3Pos3){(double)v.x, (double)v.y, (double)v.z};
}

static m3Pos3 Less(m3Pos3 a, m3Pos3 b)
{
    return (m3Pos3){a.x - b.x, a.y - b.y, a.z - b.z};
}

static double Dot(m3Pos3 a, m3Pos3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static m3Pos3 Cross(m3Pos3 a, m3Pos3 b)
{
    return (m3Pos3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static double Keep1(Vertex p, Simplex* out)
{
    p.weight = 1.0;
    out->v[0] = p;
    out->count = 1;
    return Dot(Wide(p.w), Wide(p.w));
}

// The feature of segment p, q nearest the origin. Returns the squared
// distance.
static double ReduceSegment(Vertex p, Vertex q, Simplex* out)
{
    m3Pos3 from = Wide(p.w);
    m3Pos3 e = Less(Wide(q.w), from);
    double ee = Dot(e, e);
    double t = ee > 0.0 ? -Dot(from, e) / ee : 0.0;
    if (t <= 0.0)
    {
        return Keep1(p, out);
    }
    if (t >= 1.0)
    {
        return Keep1(q, out);
    }
    p.weight = 1.0 - t;
    q.weight = t;
    out->v[0] = p;
    out->v[1] = q;
    out->count = 2;
    m3Pos3 c = {from.x + t * e.x, from.y + t * e.y, from.z + t * e.z};
    return Dot(c, c);
}

// The feature of triangle a, b, c nearest the origin: the face when the
// origin projects inside it, else the nearest of the edges the origin
// lies beyond, those opposite a negative barycentric weight, the first
// on ties. A degenerate triangle tries all three edges.
static double ReduceTriangle(Vertex a, Vertex b, Vertex c, Simplex* out)
{
    m3Pos3 pa = Wide(a.w);
    m3Pos3 pb = Wide(b.w);
    m3Pos3 pc = Wide(c.w);
    m3Pos3 n = Cross(Less(pb, pa), Less(pc, pa));
    double nn = Dot(n, n);
    // Barycentric weights of the origin's projection, times |n|^2, from
    // the sub-triangles it forms with each edge.
    double wa = nn > 0.0 ? Dot(n, Cross(pb, pc)) : -1.0;
    double wb = nn > 0.0 ? Dot(n, Cross(pc, pa)) : -1.0;
    double wc = nn > 0.0 ? Dot(n, Cross(pa, pb)) : -1.0;
    if (wa >= 0.0 && wb >= 0.0 && wc >= 0.0)
    {
        a.weight = wa / nn;
        b.weight = wb / nn;
        c.weight = wc / nn;
        out->v[0] = a;
        out->v[1] = b;
        out->v[2] = c;
        out->count = 3;
        double h = Dot(n, pa);
        return h * h / nn;
    }
    // Start from vertex a, so even non-finite input leaves a valid
    // simplex behind.
    Simplex edge;
    memset(&edge, 0, sizeof(edge)); // gcc cannot see each use follows a write
    double best = Keep1(a, out);
    if (wc < 0.0)
    {
        double d = ReduceSegment(a, b, &edge);
        if (d <= best)
        {
            *out = edge;
            best = d;
        }
    }
    if (wa < 0.0)
    {
        double d = ReduceSegment(b, c, &edge);
        if (d < best)
        {
            *out = edge;
            best = d;
        }
    }
    if (wb < 0.0)
    {
        double d = ReduceSegment(c, a, &edge);
        if (d < best)
        {
            *out = edge;
            best = d;
        }
    }
    return best;
}

// Six times the signed volume of the tetrahedron o, a, b, c.
static double Volume6(m3Pos3 o, m3Pos3 a, m3Pos3 b, m3Pos3 c)
{
    return Dot(Less(a, o), Cross(Less(b, o), Less(c, o)));
}

// A tetrahedron holding the origin stays whole with its barycentric
// weights, the signed volumes the origin forms with each face; otherwise
// the nearest of its faces wins, the first on ties. Returns the squared
// distance, zero when enclosed.
static double ReduceTetrahedron(Simplex* s)
{
    Vertex* v = s->v;
    const m3Pos3 o = {0.0, 0.0, 0.0};
    const m3Pos3 w[4] = {Wide(v[0].w), Wide(v[1].w), Wide(v[2].w), Wide(v[3].w)};
    double total = Volume6(w[0], w[1], w[2], w[3]);
    double part[4] = {Volume6(o, w[1], w[2], w[3]), Volume6(w[0], o, w[2], w[3]),
                      Volume6(w[0], w[1], o, w[3]), Volume6(w[0], w[1], w[2], o)};
    bool inside = total != 0.0;
    for (int32_t i = 0; i < 4 && inside; ++i)
    {
        inside = total > 0.0 ? part[i] >= 0.0 : part[i] <= 0.0;
    }
    if (inside)
    {
        for (int32_t i = 0; i < 4; ++i)
        {
            v[i].weight = part[i] / total;
        }
        return 0.0;
    }
    // Only faces the origin lies beyond, those opposite a vertex whose
    // volume has the wrong sign, can hold the nearest point.
    static const int32_t faces[4][3] = {{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}};
    // Start from vertex 0, so even non-finite input leaves a valid
    // simplex behind; the first face tried replaces it.
    Simplex best;
    double bestDist = Keep1(v[0], &best);
    bool tried = false;
    for (int32_t f = 0; f < 4; ++f)
    {
        if (total > 0.0 ? part[f] >= 0.0 : (total < 0.0 ? part[f] <= 0.0 : false))
        {
            continue;
        }
        Simplex face;
        double d = ReduceTriangle(v[faces[f][0]], v[faces[f][1]], v[faces[f][2]], &face);
        if (!tried || d < bestDist)
        {
            tried = true;
            best = face;
            bestDist = d;
        }
    }
    *s = best;
    return bestDist;
}

static double Reduce(Simplex* s)
{
    switch (s->count)
    {
    case 1:
        return Dot(Wide(s->v[0].w), Wide(s->v[0].w));
    case 2:
        return ReduceSegment(s->v[0], s->v[1], s);
    case 3:
        return ReduceTriangle(s->v[0], s->v[1], s->v[2], s);
    default:
        return ReduceTetrahedron(s);
    }
}

// A point of the simplex by its weights: of A, of B, or of the difference of the two.
static m3Pos3 Blend(const Simplex* s, int32_t which)
{
    m3Pos3 p = {0.0, 0.0, 0.0};
    for (int32_t i = 0; i < s->count; ++i)
    {
        m3Pos3 q = Wide(which == 0 ? s->v[i].a : (which == 1 ? s->v[i].b : s->v[i].w));
        double weight = s->v[i].weight;
        p = (m3Pos3){p.x + weight * q.x, p.y + weight * q.y, p.z + weight * q.z};
    }
    return p;
}

static m3Vec3 Narrow(m3Pos3 v)
{
    return (m3Vec3){(float)v.x, (float)v.y, (float)v.z};
}

M3_NODISCARD static bool Repeats(const Simplex* s, int32_t ia, int32_t ib)
{
    for (int32_t i = 0; i < s->count; ++i)
    {
        if (s->v[i].ia == ia && s->v[i].ib == ib)
        {
            return true;
        }
    }
    return false;
}

m3DistanceOutput m3ShapeDistance(const m3DistanceInput* input)
{
    m3DistanceOutput output;
    memset(&output, 0, sizeof(output));
    Simplex s;
    s.v[0] = MakeVertex(input, 0, 0);
    s.count = 1;
    bool enclosed = false;
    int32_t iteration = 0;
    for (; iteration < M3_MAX_GJK_ITERATIONS; ++iteration)
    {
        Simplex before = s;
        double vv = Reduce(&s);
        double scale = 0.0;
        for (int32_t i = 0; i < s.count; ++i)
        {
            double size = Dot(Wide(s.v[i].w), Wide(s.v[i].w));
            scale = size > scale ? size : scale;
        }
        // The origin on the simplex, up to rounding against its own size.
        if (s.count == 4 || vv <= 1.0e-12 * scale)
        {
            // The origin is enclosed or lies on the simplex: the cores
            // overlap or touch, and either way their distance is zero.
            enclosed = true;
            break;
        }
        // The support point opposite the nearest point v: A's farthest
        // along v, B's farthest against it.
        m3Pos3 gap = Blend(&s, 2);
        m3Vec3 v = Narrow(gap);
        int32_t ia = Support(&input->proxyA, v);
        m3Vec3 backInB = m3InvRotateVec3(input->q, m3Neg3(v));
        int32_t ib = Support(&input->proxyB, backInB);
        Vertex w = MakeVertex(input, ia, ib);
        // Rounding can send the search around in a circle at the answer. The
        // last round adds no point, as one that Reduce has not weighed would
        // spoil the answer.
        if (Repeats(&before, ia, ib) || vv - Dot(gap, Wide(w.w)) <= 1.0e-6 * vv ||
            iteration == M3_MAX_GJK_ITERATIONS - 1)
        {
            break; // no further gain
        }
        s.v[s.count++] = w;
    }
    output.iterations = iteration;
    for (int32_t i = 0; i < s.count; ++i)
    {
        output.featureA |= s.v[i].ia < 32 ? 1u << s.v[i].ia : 0u;
    }
    m3Pos3 onA = Blend(&s, 0);
    m3Pos3 onB = enclosed ? onA : Blend(&s, 1);
    m3Vec3 gap = Narrow(Less(onB, onA));
    output.pointA = Narrow(onA);
    output.pointB = Narrow(onB);
    float distance = m3Length3(gap);
    if (enclosed || !(distance > 0.0f))
    {
        return output; // overlapping cores: zero distance, no normal
    }
    output.normal = m3MulSV3(1.0f / distance, gap);
    output.distance = distance;
    if (input->useRadii)
    {
        float rA = input->proxyA.radius;
        float rB = input->proxyB.radius;
        output.distance = m3MaxF(0.0f, distance - rA - rB);
        output.pointA = m3Add3(output.pointA, m3MulSV3(rA, output.normal));
        output.pointB = m3Sub3(output.pointB, m3MulSV3(rB, output.normal));
    }
    return output;
}

// --- Time of impact --------------------------------------------------

// Normalized linear interpolation of a sweep's rotation, on the short
// arc.
static m3Quat SweepRotationAt(const m3Sweep* sweep, float time)
{
    m3Quat q1 = sweep->q1;
    m3Quat q2 = sweep->q2;
    if (q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w < 0.0f)
    {
        q2 = (m3Quat){-q2.x, -q2.y, -q2.z, -q2.w};
    }
    m3Quat q = {q1.x + time * (q2.x - q1.x), q1.y + time * (q2.y - q1.y),
                q1.z + time * (q2.z - q1.z), q1.w + time * (q2.w - q1.w)};
    return m3NormalizeQuat(q);
}

m3Transform m3GetSweepTransform(const m3Sweep* sweep, float time)
{
    m3Transform transform;
    transform.q = SweepRotationAt(sweep, time);
    m3Vec3 c = m3Add3(sweep->c1, m3MulSV3(time, m3Sub3(sweep->c2, sweep->c1)));
    m3Vec3 r = m3RotateVec3(transform.q, sweep->localCenter);
    transform.p.x = (double)(c.x - r.x);
    transform.p.y = (double)(c.y - r.y);
    transform.p.z = (double)(c.z - r.z);
    return transform;
}

// The fastest the swept rotation turns, in radians per unit of sweep
// time. Interpolating unit quaternions half an angle a apart turns the
// quaternion at most 2 tan(a / 2) per unit time, at the middle of the
// sweep, and the body by twice that; tan(a / 2) = sin a / (1 + cos a).
float m3SweepAngularRateBound(const m3Sweep* sweep)
{
    m3Quat a = sweep->q1;
    m3Quat b = sweep->q2;
    float c = m3AbsF(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    // From the turn itself: one minus the cosine of a small one rounds to nothing.
    m3Quat turn = m3MulQuat((m3Quat){-a.x, -a.y, -a.z, a.w}, b);
    return 4.0f * m3Length3((m3Vec3){turn.x, turn.y, turn.z}) / (1.0f + c);
}

m3Vec3 m3SweepTurn(const m3Sweep* sweep, const m3DistanceProxy* proxy)
{
    m3Quat a = sweep->q1;
    m3Quat b = sweep->q2;
    m3Quat back = {-a.x, -a.y, -a.z, a.w};
    m3Quat own = m3MulQuat(back, b);  // the turn in the body's frame
    m3Quat turn = m3MulQuat(b, back); // and in the world's
    m3Vec3 axis = {own.x, own.y, own.z};
    float sine = m3Length3(axis);
    if (sine == 0.0f)
    {
        return (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    float most = 0.0f;
    for (int32_t i = 0; i < proxy->count; ++i)
    {
        m3Vec3 arm = m3Sub3(proxy->points[i], sweep->localCenter);
        most = m3MaxF(most, m3Length3(m3Cross3(axis, arm)));
    }
    float scale = m3SweepAngularRateBound(sweep) * most / (sine * sine);
    return m3MulSV3(scale, (m3Vec3){turn.x, turn.y, turn.z});
}

// A sweep's frame for one time of impact. A sweep whose two rotations
// are equal does not turn: each q2 - q1 is an exact zero, so its
// interpolated rotation, and its center rotated by it, come out the same
// bits at every time t >= 0, and they are worked out once instead of at
// every step of the advance.
typedef struct SweepFrame
{
    bool still;
    m3Quat q;
    m3Vec3 r;
} SweepFrame;

static SweepFrame MakeSweepFrame(const m3Sweep* sweep)
{
    SweepFrame frame;
    m3Quat q1 = sweep->q1;
    m3Quat q2 = sweep->q2;
    frame.still = q1.x == q2.x && q1.y == q2.y && q1.z == q2.z && q1.w == q2.w;
    frame.q = SweepRotationAt(sweep, 0.0f);
    frame.r = m3RotateVec3(frame.q, sweep->localCenter);
    return frame;
}

// m3GetSweepTransform, bit for bit, reusing a still sweep's rotation.
static m3Transform SweepTransformAt(const m3Sweep* sweep, const SweepFrame* frame, float t)
{
    if (!frame->still)
    {
        return m3GetSweepTransform(sweep, t);
    }
    m3Transform transform;
    transform.q = frame->q;
    m3Vec3 c = m3Add3(sweep->c1, m3MulSV3(t, m3Sub3(sweep->c2, sweep->c1)));
    transform.p.x = (double)(c.x - frame->r.x);
    transform.p.y = (double)(c.y - frame->r.y);
    transform.p.z = (double)(c.z - frame->r.z);
    return transform;
}

// The core distance of the two proxies at sweep time t, with the normal
// turned into the sweep frame.
static m3DistanceOutput DistanceAt(const m3TOIInput* input, const m3Sweep* sweepA,
                                   const m3Sweep* sweepB, const SweepFrame frames[2], float t)
{
    m3Transform xfA = SweepTransformAt(sweepA, &frames[0], t);
    m3Transform xfB = SweepTransformAt(sweepB, &frames[1], t);
    m3DistanceInput in;
    in.proxyA = input->proxyA;
    in.proxyB = input->proxyB;
    m3Quat conjA = {-xfA.q.x, -xfA.q.y, -xfA.q.z, xfA.q.w};
    in.q = m3MulQuat(conjA, xfB.q);
    m3Vec3 d = {(float)(xfB.p.x - xfA.p.x), (float)(xfB.p.y - xfA.p.y), (float)(xfB.p.z - xfA.p.z)};
    in.p = m3InvRotateVec3(xfA.q, d);
    in.useRadii = false;
    m3DistanceOutput out = m3ShapeDistance(&in);
    out.normal = m3RotateVec3(xfA.q, out.normal);
    return out;
}

m3TOIOutput m3TimeOfImpact(const m3TOIInput* input)
{
    m3TOIOutput output;
    output.state = m3_toiStateUnknown;
    output.fraction = input->maxFraction;
    output.normal = (m3Vec3){0.0f, 0.0f, 0.0f};

    // Both sweeps relative to A's start, so the kernel sees small numbers.
    m3Sweep sweepA = input->sweepA;
    m3Sweep sweepB = input->sweepB;
    m3Vec3 origin = sweepA.c1;
    sweepA.c1 = m3Sub3(sweepA.c1, origin);
    sweepA.c2 = m3Sub3(sweepA.c2, origin);
    sweepB.c1 = m3Sub3(sweepB.c1, origin);
    sweepB.c2 = m3Sub3(sweepB.c2, origin);

    // The core distance a hit stops at. Rounded pairs stop a linear slop
    // into each other, so the contact that follows is a firm one; sharp
    // pairs stop a slop apart, which keeps the normal defined.
    const float linearSlop = 0.005f;
    float target = m3MaxF(linearSlop, input->proxyA.radius + input->proxyB.radius - linearSlop);
    float tolerance = 0.25f * linearSlop;
    m3Vec3 velocity = m3Sub3(m3Sub3(sweepB.c2, sweepB.c1), m3Sub3(sweepA.c2, sweepA.c1));
    SweepFrame frames[2] = {MakeSweepFrame(&sweepA), MakeSweepFrame(&sweepB)};
    const m3Vec3 none = {0.0f, 0.0f, 0.0f};
    const bool turns = !frames[0].still || !frames[1].still;
    m3Vec3 turnA = frames[0].still ? none : m3SweepTurn(&sweepA, &input->proxyA);
    m3Vec3 turnB = frames[1].still ? none : m3SweepTurn(&sweepB, &input->proxyB);
    float t = 0.0f;
    m3Vec3 last = none; // the normal it last moved on by
    for (int32_t iteration = 0; iteration < M3_SWEEP_LOOKS; ++iteration)
    {
        m3DistanceOutput d = DistanceAt(input, &sweepA, &sweepB, frames, t);
        if (d.distance < target + tolerance)
        {
            output.state = iteration == 0 ? m3_toiStateOverlapped : m3_toiStateHit;
            output.fraction = t;
            // A step that a float's rounding took into the shape leaves none.
            output.normal = m3Dot3(d.normal, d.normal) > 0.0f ? d.normal : last;
            return output;
        }
        last = d.normal;
        float spin =
            turns ? m3Length3(m3Cross3(turnA, d.normal)) + m3Length3(m3Cross3(turnB, d.normal))
                  : 0.0f;
        float bound = spin - m3Dot3(velocity, d.normal);
        if (!(bound > 0.0f))
        {
            output.state = m3_toiStateSeparated; // the gap cannot shrink
            return output;
        }
        t += (d.distance - target) / bound;
        // Only past maxFraction: a hit at exactly that fraction is a tie
        // with the caller's best, which its own rule breaks.
        if (t > input->maxFraction)
        {
            output.state = m3_toiStateSeparated;
            return output;
        }
    }
    output.state = m3_toiStateFailed;
    output.fraction = t;
    return output;
}

// --- Time of impact by ray cast ----------------------------------------

// The cast in A's frame: B's pose at fraction 0 and the path it moves
// along, with the distance a hit stops at.
typedef struct RayCast
{
    m3DistanceInput in; // B placed at fraction 0
    m3Vec3 path;        // B's motion over the whole sweep, frame A
    m3Quat qA;          // A's rotation, to turn the normal back
    float target;
    float tolerance;
    float maxFraction;
    bool boxA;         // A is a box hull in m3BuildBoxHull's order
    bool placed;       // B's points are placed below: it has at most two
    m3Vec3 placedB[2]; // B's points in A's frame at fraction 0
} RayCast;

bool m3ProxyIsBox(const m3DistanceProxy* proxy)
{
    if (proxy->count != 8 || proxy->radius != 0.0f)
    {
        return false;
    }
    const m3Vec3* p = proxy->points;
    float x = p[6].x;
    float y = p[6].y;
    float z = p[6].z;
    if (!(x > 0.0f && y > 0.0f && z > 0.0f))
    {
        return false;
    }
    // The corners in order are --- +-- ++- -+- --+ +-+ +++ -++ (x, y, z),
    // compared all at once: a cast asks this of every shape it reaches.
    float nx = -x;
    float ny = -y;
    float nz = -z;
    bool xs = (p[0].x == nx) & (p[1].x == x) & (p[2].x == x) & (p[3].x == nx) & (p[4].x == nx) &
              (p[5].x == x) & (p[7].x == nx);
    bool ys = (p[0].y == ny) & (p[1].y == ny) & (p[2].y == y) & (p[3].y == y) & (p[4].y == ny) &
              (p[5].y == ny) & (p[7].y == y);
    bool zs = (p[0].z == nz) & (p[1].z == nz) & (p[2].z == nz) & (p[3].z == nz) & (p[4].z == z) &
              (p[5].z == z) & (p[7].z == z);
    return xs & ys & zs;
}

static RayCast MakeRayCast(const m3TOIInput* input, const SweepFrame* fa, const SweepFrame* fb,
                           bool boxA)
{
    RayCast rc;
    rc.in.proxyA = input->proxyA;
    rc.in.proxyB = input->proxyB;
    m3Quat conjA = {-fa->q.x, -fa->q.y, -fa->q.z, fa->q.w};
    rc.in.q = m3MulQuat(conjA, fb->q);
    m3Vec3 startA = m3Sub3(input->sweepA.c1, fa->r);
    m3Vec3 startB = m3Sub3(input->sweepB.c1, fb->r);
    rc.in.p = m3InvRotateVec3(fa->q, m3Sub3(startB, startA));
    rc.in.useRadii = false;
    m3Vec3 moveA = m3Sub3(input->sweepA.c2, input->sweepA.c1);
    m3Vec3 moveB = m3Sub3(input->sweepB.c2, input->sweepB.c1);
    rc.path = m3InvRotateVec3(fa->q, m3Sub3(moveB, moveA));
    rc.qA = fa->q;
    const float linearSlop = 0.005f;
    rc.target = m3MaxF(linearSlop, input->proxyA.radius + input->proxyB.radius - linearSlop);
    rc.tolerance = 0.25f * linearSlop;
    rc.maxFraction = input->maxFraction;
    M3_ASSERT(boxA == m3ProxyIsBox(&input->proxyA));
    rc.boxA = boxA;
    // A cast's B is mostly a sphere or a capsule: its points are placed
    // once, as MakeVertex places them, instead of at every support.
    rc.placed = input->proxyB.count <= 2;
    for (int32_t i = 0; rc.placed && i < input->proxyB.count; ++i)
    {
        rc.placedB[i] = m3Add3(m3RotateVec3(rc.in.q, input->proxyB.points[i]), rc.in.p);
    }
    return rc;
}

// The corner of a box hull in m3BuildBoxHull's order on the side of each
// axis d points to. Where d is 0 on an axis both sides tie, and the
// corner is the lowest of the tied ones, as a scan of the corners in
// order picks. So the two pick the same corner except where rounding
// makes a scan's dot products tie or cross.
static int32_t BoxSupport(m3Vec3 d)
{
    static const int8_t corner[27] = {0, 0, 1, 0, 0, 1, 3, 2, 2, 0, 0, 1, 0, 0,
                                      1, 3, 2, 2, 4, 4, 5, 4, 4, 5, 7, 6, 6};
    int32_t sx = d.x > 0.0f ? 2 : d.x < 0.0f ? 0 : 1;
    int32_t sy = d.y > 0.0f ? 2 : d.y < 0.0f ? 0 : 1;
    int32_t sz = d.z > 0.0f ? 2 : d.z < 0.0f ? 0 : 1;
    return corner[sx + 3 * sy + 9 * sz];
}

// MakeVertex for a ray cast, with B's points placed once.
static Vertex CastVertex(const RayCast* rc, int32_t ia, int32_t ib)
{
    if (!rc->placed)
    {
        return MakeVertex(&rc->in, ia, ib);
    }
    Vertex v;
    v.a = rc->in.proxyA.points[ia];
    v.b = rc->placedB[ib];
    v.w = m3Sub3(v.b, v.a);
    v.weight = 1.0;
    v.ia = ia;
    v.ib = ib;
    return v;
}

// The support points of A along v and of B against it. A proxy of one
// point supports with it whatever the direction, so its direction is not
// turned into its frame.
static Vertex CastSupport(const RayCast* rc, m3Vec3 v)
{
    int32_t ia = rc->boxA                   ? BoxSupport(v)
                 : rc->in.proxyA.count == 1 ? 0
                                            : Support(&rc->in.proxyA, v);
    int32_t ib = rc->in.proxyB.count == 1
                     ? 0
                     : Support(&rc->in.proxyB, m3InvRotateVec3(rc->in.q, m3Neg3(v)));
    return CastVertex(rc, ia, ib);
}

// A vertex's difference point with B moved along the path to the
// current fraction, less A.
static void PlaceVertex(Vertex* v, m3Vec3 offset)
{
    v->w = m3Add3(m3Sub3(v->b, v->a), offset);
}

// Ends a ray cast at a fraction: overlapped at the start, else a hit
// with the gap's direction as its normal, turned back into the world.
static m3TOIOutput EndCast(const RayCast* rc, float lambda, m3Vec3 v)
{
    m3TOIOutput output;
    output.state = lambda == 0.0f ? m3_toiStateOverlapped : m3_toiStateHit;
    output.fraction = lambda;
    output.normal = (m3Vec3){0.0f, 0.0f, 0.0f};
    float length = m3Length3(v);
    if (lambda > 0.0f && length > 0.0f)
    {
        output.normal = m3RotateVec3(rc->qA, m3MulSV3(1.0f / length, v));
    }
    return output;
}

// The gap at a fraction the cast has stopped at: GJK carried on from
// the cast's simplex, without advancing, until a support point adds
// nothing, so the normal is the gap's direction and not the simplex's.
static m3Vec3 SettleGap(const RayCast* rc, Simplex* s, m3Vec3 v, m3Vec3 offset)
{
    for (int32_t iteration = 0; iteration < M3_MAX_GJK_ITERATIONS && s->count < 4; ++iteration)
    {
        float vv = m3Dot3(v, v);
        if (!(vv > 0.0f))
        {
            break;
        }
        Vertex w = CastSupport(rc, v);
        PlaceVertex(&w, offset);
        if (Repeats(s, w.ia, w.ib) || vv - m3Dot3(v, w.w) <= 1.0e-6f * vv)
        {
            break;
        }
        s->v[s->count++] = w;
        (void)Reduce(s);
        v = Narrow(Blend(s, 2));
    }
    return s->count == 4 ? (m3Vec3){0.0f, 0.0f, 0.0f} : v;
}

typedef enum CastStep
{
    castMoved, // the fraction moved on
    castStill, // the step is below the fraction's rounding
    castMiss,  // the gap cannot shrink, or shrinks only past maxFraction
} CastStep;

// Moves the fraction to where B's path brings a gap that reaches reach
// / |v| along v down to the target. The reach is the support plane's or,
// once GJK has settled with the plane within the target, v's own: the
// plane's bound loses v's rounding times the size of the cores, a
// millimetre on a box 100 m wide, and v does not. So the cast advances
// by v there, as m3TimeOfImpact advances by the distance.
static CastStep Advance(const RayCast* rc, m3Vec3 v, float reach, float length, float* lambda)
{
    float closing = -m3Dot3(v, rc->path);
    if (!(closing > 0.0f))
    {
        return castMiss;
    }
    float next = *lambda + (reach - rc->target * length) / closing;
    if (next == *lambda)
    {
        return castStill;
    }
    *lambda = next;
    // Only past maxFraction: a hit at exactly that fraction is a tie with
    // the caller's best, which its own rule breaks.
    return next > rc->maxFraction ? castMiss : castMoved;
}

// The GJK ray cast: v is the nearest point of the simplex, B's moved core
// less A's, to the origin, so |v| bounds the gap from above and v.w / |v|
// from below, w the support point opposite v. A plane that keeps the
// cores more than the target apart advances the fraction to where B's
// path meets it; otherwise w joins the simplex. The advance never passes
// the first fraction the cores come within the target, and the cast
// stops, as m3TimeOfImpact does, once the gap is within the target plus
// the tolerance: overlapped at the start, else a hit. At the start it
// advances only once the gap is known to be wider than that.
static m3TOIOutput CastRay(const RayCast* rc)
{
    m3TOIOutput output;
    output.state = m3_toiStateFailed;
    output.fraction = 0.0f;
    output.normal = (m3Vec3){0.0f, 0.0f, 0.0f};
    float lambda = 0.0f;
    Simplex s;
    s.count = 0;
    m3Vec3 v = CastVertex(rc, 0, 0).w;
    m3Vec3 last = v; // the gap it last moved on along
    float limit = rc->target + rc->tolerance;
    for (int32_t iteration = 0; iteration < 64; ++iteration)
    {
        float vv = m3Dot3(v, v);
        if (s.count == 4 || vv < limit * limit)
        {
            // Within the target and the tolerance: overlapped at the
            // start, else the hit, its normal the settled gap's. A cast
            // from tens of kilometers away can land with the gap lost in a
            // float's step: then the one that brought it there tells more.
            m3Vec3 gap = lambda > 0.0f ? SettleGap(rc, &s, v, m3MulSV3(lambda, rc->path)) : v;
            bool lost = 4.0f * m3Length3(gap) < rc->target;
            return EndCast(rc, lambda, lost ? last : gap);
        }
        Vertex w = CastSupport(rc, v);
        PlaceVertex(&w, m3MulSV3(lambda, rc->path));
        float length = sqrtf(vv);
        float vw = m3Dot3(v, w.w);
        bool repeats = Repeats(&s, w.ia, w.ib);
        bool spent = repeats || vv - vw <= 1.0e-6f * vv;
        bool separated = vw > rc->target * length;
        // The gap's reach along v, times |v|: the support plane's once it
        // keeps the cores more than the target apart, else, once GJK has
        // settled, v's own while v is past the limit (see Advance).
        float reach = -1.0f;
        if (separated && (lambda > 0.0f || vw >= limit * length || spent))
        {
            reach = vw;
        }
        else if (spent)
        {
            if (!(vv > limit * limit))
            {
                return EndCast(rc, lambda, v); // v is the gap, within the target
            }
            reach = vv;
        }
        if (reach >= 0.0f)
        {
            CastStep step = Advance(rc, v, reach, length, &lambda);
            if (step == castMiss)
            {
                output.state = m3_toiStateSeparated;
                return output;
            }
            if (step == castMoved)
            {
                last = v;
                m3Vec3 offset = m3MulSV3(lambda, rc->path);
                for (int32_t i = 0; i < s.count; ++i)
                {
                    PlaceVertex(&s.v[i], offset);
                }
                PlaceVertex(&w, offset);
            }
            else if (spent)
            {
                return EndCast(rc, lambda, v); // the rest is below a step
            }
        }
        if (!repeats)
        {
            s.v[s.count++] = w;
        }
        (void)Reduce(&s);
        v = Narrow(Blend(&s, 2));
    }
    output.fraction = lambda;
    return output;
}

m3TOIOutput m3CastTimeOfImpact(const m3TOIInput* input, bool boxA)
{
    SweepFrame fa = MakeSweepFrame(&input->sweepA);
    SweepFrame fb = MakeSweepFrame(&input->sweepB);
    if (!fa.still || !fb.still)
    {
        return m3TimeOfImpact(input);
    }
    RayCast rc = MakeRayCast(input, &fa, &fb, boxA);
    return CastRay(&rc);
}
