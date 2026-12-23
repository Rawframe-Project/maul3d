// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The part of a shape below a plane. All of it in double and from the four
// operations and the square root alone, so every platform answers alike.

#include "fpenv.h"
#include "misuse.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

enum
{
    MAX_CUTS = 3, // a slab's two planes, then the surface
    // A cut leaves two triangles beside the one that goes on, and the last
    // one left is taken up first, so no more than this wait at once.
    MAX_PENDING = 2 * MAX_CUTS,
    GAUSS_NODES = 8
};

// A part smaller than this share of the whole counts as none: its center
// would be rounding.
#define LEAST_SHARE 1.0e-9

#define PI 3.14159265358979323846

// A volume and the volume times its center.
typedef struct Moments
{
    double volume;
    m3Pos3 first;
} Moments;

// Points p with dot(normal, p) <= offset are kept.
typedef struct Cut
{
    m3Pos3 normal;
    double offset;
} Cut;

static double MinD(double a, double b)
{
    return a < b ? a : b;
}

static double MaxD(double a, double b)
{
    return a > b ? a : b;
}

static double Dot(m3Pos3 a, m3Pos3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static m3Pos3 Cross(m3Pos3 a, m3Pos3 b)
{
    return (m3Pos3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// a + s b
static m3Pos3 MulAdd(m3Pos3 a, double s, m3Pos3 b)
{
    return (m3Pos3){a.x + s * b.x, a.y + s * b.y, a.z + s * b.z};
}

static m3Pos3 Sub(m3Pos3 a, m3Pos3 b)
{
    return MulAdd(a, -1.0, b);
}

static m3Pos3 Widen(m3Vec3 v)
{
    return (m3Pos3){(double)v.x, (double)v.y, (double)v.z};
}

// v at unit length; false for one without a length. v is finite.
M3_NODISCARD static bool Unit(m3Vec3 v, m3Pos3* out)
{
    m3Pos3 d = Widen(v);
    double length = sqrt(Dot(d, d));
    if (!(length > 0.0))
    {
        return false;
    }
    *out = (m3Pos3){d.x / length, d.y / length, d.z / length};
    return true;
}

// v turned by q, or back by it when turn is -1.
static m3Pos3 Rotate(m3Quat q, double turn, m3Pos3 v)
{
    m3Pos3 u = {turn * (double)q.x, turn * (double)q.y, turn * (double)q.z};
    double w = (double)q.w;
    double k = 2.0 / (Dot(u, u) + w * w);
    m3Pos3 c = Cross(u, v);
    return MulAdd(MulAdd(v, k * w, c), k, Cross(u, c));
}

static void AddPart(Moments* sum, double volume, m3Pos3 center)
{
    sum->volume += volume;
    sum->first = MulAdd(sum->first, volume, center);
}

// What the pyramid from the origin to a triangle adds.
static void AddTriangle(Moments* sum, const m3Pos3 p[3])
{
    double volume = Dot(p[0], Cross(p[1], p[2])) / 6.0;
    AddPart(sum, volume,
            MulAdd((m3Pos3){0.0, 0.0, 0.0}, 0.25, MulAdd(MulAdd(p[0], 1.0, p[1]), 1.0, p[2])));
}

typedef struct Cutter
{
    m3Pos3 points[M3_HULL_MAX_VERTS];  // the hull's, from its center
    uint8_t beyond[M3_HULL_MAX_VERTS]; // bit k: the point is past cut k
    int32_t pointCount;
    Cut cuts[MAX_CUTS];
    int32_t count;
    int32_t surface; // the surface's index, the last one, or count without it
    Moments whole;   // within the slab
    Moments below;   // and below the surface
    double area;     // that the surface cuts out
} Cutter;

typedef struct Piece
{
    m3Pos3 p[3];
    int32_t next; // the first cut it has not met
} Piece;

typedef struct Pieces
{
    Piece list[MAX_PENDING];
    int32_t count;
} Pieces;

static void Leave(Pieces* pending, m3Pos3 a, m3Pos3 b, m3Pos3 c, int32_t next)
{
    M3_ASSERT(pending->count < MAX_PENDING);
    pending->list[pending->count++] = (Piece){{a, b, c}, next};
}

// Where an edge meets a cut, from its end inside and its end beyond, with
// their heights over the cut. All triangles at an edge ask this way round and
// get the same point to the bit.
static m3Pos3 Meet(m3Pos3 in, double height, m3Pos3 beyond, double heightBeyond)
{
    return MulAdd(in, height / (height - heightBeyond), Sub(beyond, in));
}

// Cuts a triangle by cut k, in place; false when nothing of it is left. A
// plane crosses a triangle once or not at all, however the corners are
// rounded, which it does not do for a face of more corners. So where two
// corners are kept, the four left make two triangles again. The solid is
// closed by a lid over the cut: the sum of the triangles from one point of
// the cut to every edge that it makes. Triangles that meet have their edge in
// common to the bit before and after every cut, so the lid closes too.
M3_NODISCARD static bool CutTriangle(Cutter* c, int32_t k, m3Pos3 p[3], Pieces* pending)
{
    const Cut* cut = &c->cuts[k];
    double h[3];
    int32_t beyond = 0;
    for (int32_t i = 0; i < 3; ++i)
    {
        h[i] = Dot(cut->normal, p[i]) - cut->offset;
        beyond += h[i] > 0.0 ? 1 : 0;
    }
    if (beyond == 0 || beyond == 3)
    {
        return beyond == 0;
    }
    // The corner that is alone on its side, and the two after it.
    int32_t a = 0;
    while ((h[a] > 0.0) != (beyond == 1))
    {
        a += 1;
    }
    int32_t b = (a + 1) % 3;
    int32_t d = (a + 2) % 3;
    m3Pos3 back;  // where the triangle's rim comes back in
    m3Pos3 leave; // and where it leaves
    if (beyond == 1)
    {
        back = Meet(p[b], h[b], p[a], h[a]);
        leave = Meet(p[d], h[d], p[a], h[a]);
        Leave(pending, back, p[d], leave, k + 1);
        p[a] = back;
    }
    else
    {
        leave = Meet(p[a], h[a], p[b], h[b]);
        back = Meet(p[a], h[a], p[d], h[d]);
        p[b] = leave;
        p[d] = back;
    }
    m3Pos3 foot = MulAdd((m3Pos3){0.0, 0.0, 0.0}, cut->offset, cut->normal);
    Leave(pending, foot, back, leave, k + 1);
    if (k == c->surface)
    {
        c->area += 0.5 * Dot(cut->normal, Cross(Sub(back, foot), Sub(leave, foot)));
    }
    return true;
}

// Takes a triangle of the hull and all it leaves through the cuts, and adds
// what is left.
static void TakeThrough(Cutter* c, m3Pos3 a, m3Pos3 b, m3Pos3 d)
{
    Pieces pending;
    pending.count = 0;
    Leave(&pending, a, b, d, 0);
    while (pending.count > 0)
    {
        Piece piece = pending.list[--pending.count];
        bool left = true;
        for (int32_t k = piece.next; left && k < c->count; ++k)
        {
            if (k == c->surface && k > 0)
            {
                AddTriangle(&c->whole, piece.p); // without a slab it is known
            }
            left = CutTriangle(c, k, piece.p, &pending);
        }
        if (left)
        {
            AddTriangle(c->surface < c->count ? &c->below : &c->whole, piece.p);
        }
    }
}

static void CutHull(Cutter* c, const m3HullData* hull)
{
    uint32_t slabBits = (1u << c->surface) - 1u;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        const uint8_t* corner = &hull->faceIndices[hull->faceVertStart[f]];
        for (int32_t i = 1; i + 1 < hull->faceVertCounts[f]; ++i)
        {
            const uint8_t beyond[3] = {c->beyond[corner[0]], c->beyond[corner[i]],
                                       c->beyond[corner[i + 1]]};
            const m3Pos3 p[3] = {c->points[corner[0]], c->points[corner[i]],
                                 c->points[corner[i + 1]]};
            if ((beyond[0] & beyond[1] & beyond[2] & slabBits) != 0)
            {
                continue; // past one of the slab's planes
            }
            if ((beyond[0] | beyond[1] | beyond[2]) != 0)
            {
                TakeThrough(c, p[0], p[1], p[2]);
                continue;
            }
            if (c->surface > 0)
            {
                AddTriangle(&c->whole, p);
            }
            if (c->surface < c->count)
            {
                AddTriangle(&c->below, p);
            }
        }
    }
}

// Where the hull lies to a cut: -1 all of it kept, 1 none, 0 cut in two,
// and then the cut is one the faces are taken through.
static int32_t MeetCut(Cutter* c, const Cut* cut)
{
    uint8_t bit = (uint8_t)(1u << c->count);
    bool in = false;
    bool out = false;
    for (int32_t i = 0; i < c->pointCount; ++i)
    {
        double d = Dot(cut->normal, c->points[i]) - cut->offset;
        in = in || d < 0.0;
        out = out || d > 0.0;
        c->beyond[i] = (uint8_t)(c->beyond[i] | (d > 0.0 ? bit : 0u));
    }
    if (in && out)
    {
        c->cuts[c->count++] = *cut;
        return 0;
    }
    for (int32_t i = 0; i < c->pointCount; ++i)
    {
        c->beyond[i] = (uint8_t)(c->beyond[i] & ~bit);
    }
    return out ? 1 : -1;
}

// Plane and slab, seen from a shape's center and in its frame.
typedef struct Question
{
    Cut surface;
    Cut slab[2];
    bool hasSlab;
} Question;

typedef struct Answer
{
    double volume;
    double whole;
    double area;
    m3Pos3 center; // from the shape's center, in its frame
} Answer;

// The answer from what was added up. A part with next to nothing below is
// dry, and has the center of the whole.
static Answer Settle(Moments below, Moments whole, double area)
{
    Answer a = {0.0, whole.volume, 0.0, {0.0, 0.0, 0.0}};
    if (whole.volume > 0.0)
    {
        a.center = MulAdd(a.center, 1.0 / whole.volume, whole.first);
    }
    if (below.volume > LEAST_SHARE * whole.volume)
    {
        a.volume = MinD(below.volume, whole.volume);
        a.center = MulAdd((m3Pos3){0.0, 0.0, 0.0}, 1.0 / below.volume, below.first);
        a.area = MaxD(area, 0.0);
    }
    return a;
}

static Answer AskHull(const m3HullData* hull, const Question* q)
{
    Moments all = {(double)hull->unitMass, {0.0, 0.0, 0.0}};
    Moments none = {0.0, {0.0, 0.0, 0.0}};
    Cutter c;
    memset(&c, 0, sizeof(c));
    c.pointCount = hull->vertexCount;
    for (int32_t i = 0; i < c.pointCount; ++i)
    {
        c.points[i] = Sub(Widen(hull->vertices[i]), Widen(hull->unitCom));
    }
    for (int32_t i = 0; q->hasSlab && i < 2; ++i)
    {
        if (MeetCut(&c, &q->slab[i]) > 0)
        {
            return Settle(none, none, 0.0);
        }
    }
    c.surface = c.count;
    int32_t side = MeetCut(&c, &q->surface);
    if (c.count > 0)
    {
        CutHull(&c, hull);
    }
    Moments whole = c.surface > 0 ? c.whole : all;
    if (!(whole.volume > LEAST_SHARE * all.volume))
    {
        return Settle(none, none, 0.0);
    }
    if (side != 0)
    {
        return Settle(side < 0 ? whole : none, whole, 0.0);
    }
    return Settle(c.below, whole, c.area);
}

static Answer AskSphere(double r, const Cut* surface)
{
    Moments whole = {4.0 / 3.0 * PI * r * r * r, {0.0, 0.0, 0.0}};
    Moments below = {0.0, {0.0, 0.0, 0.0}};
    double d = surface->offset; // the surface's height over the center
    if (d >= r)
    {
        return Settle(whole, whole, 0.0);
    }
    if (d > -r)
    {
        double depth = r + d;
        double rest = r - d;
        double b = 3.0 * r - depth;
        AddPart(&below, PI / 3.0 * depth * depth * b,
                MulAdd((m3Pos3){0.0, 0.0, 0.0}, -0.75 * rest * rest / b, surface->normal));
    }
    return Settle(below, whole, PI * (r - d) * (r + d));
}

// The angle in [-pi/2, pi/2] whose sine is z: halved three times, to at
// most pi/16, then its series, which is off by less than 1e-10.
static double ArcSine(double z)
{
    for (int32_t i = 0; i < 3; ++i)
    {
        z = z / sqrt(2.0 * (1.0 + sqrt(MaxD(1.0 - z * z, 0.0))));
    }
    double q = z * z;
    double series =
        1.0 / 6.0 +
        q * (3.0 / 40.0 + q * (15.0 / 336.0 + q * (105.0 / 3456.0 + q * (945.0 / 42240.0))));
    return 8.0 * z * (1.0 + q * series);
}

// A capsule along its axis: x from its middle, half the core's length to
// each side. The surface stands at height e under the middle, rises
// against the axis by c and against the way across it by s.
typedef struct Rod
{
    double r;
    double half;
    double e;
    double c;
    double s;
    double volume;
    double along;  // volume times x
    double across; // volume times the way across
    double area;
} Rod;

// The squared radius of the capsule's disc at x; cap is the middle of the
// ball it belongs to, or x itself between the two.
static double DiscSquared(const Rod* rod, double x, double cap)
{
    return MaxD((rod->r - (x - cap)) * (rod->r + (x - cap)), 0.0);
}

// A stretch from a to b that is wholly below: exact, as the discs' area is
// a square of x at most.
static void AddWetStretch(Rod* rod, double a, double b, const double* cap)
{
    double m = 0.5 * (a + b);
    double k = PI * (b - a) / 6.0;
    double da = k * DiscSquared(rod, a, cap != NULL ? *cap : a);
    double dm = k * 4.0 * DiscSquared(rod, m, cap != NULL ? *cap : m);
    double db = k * DiscSquared(rod, b, cap != NULL ? *cap : b);
    rod->volume += da + dm + db;
    rod->along += a * da + m * dm + b * db;
}

// A stretch whose discs the surface cuts, by Gauss's rule. The discs start
// and stop being cut like a root, so the nodes run over a step with a flat
// start and end, which makes that smooth.
static void AddCutStretch(Rod* rod, double a, double b, const double* cap)
{
    static const double node[GAUSS_NODES / 2] = {0.1834346424956498, 0.5255324099163290,
                                                 0.7966664774136267, 0.9602898564975363};
    static const double weight[GAUSS_NODES / 2] = {0.3626837833783620, 0.3137066458778873,
                                                   0.2223810344533745, 0.1012285362903763};
    for (int32_t i = 0; i < GAUSS_NODES; ++i)
    {
        double w = 0.5 + ((i & 1) != 0 ? 0.5 : -0.5) * node[i / 2];
        double x = a + (b - a) * w * w * (3.0 - 2.0 * w);
        double dx = 0.5 * weight[i / 2] * (b - a) * 6.0 * w * (1.0 - w);
        double disc = DiscSquared(rod, x, cap != NULL ? *cap : x);
        double t = -(rod->e + rod->c * x) / rod->s; // the surface, across the axis
        double chord = disc - t * t;                // half the chord, squared
        if (!(chord > 0.0))
        {
            if (t > 0.0)
            {
                rod->volume += dx * PI * disc;
                rod->along += dx * x * PI * disc;
            }
            continue;
        }
        double root = sqrt(chord);
        double wet = disc * (0.5 * PI + ArcSine(t / sqrt(disc))) + t * root;
        rod->volume += dx * wet;
        rod->along += dx * x * wet;
        rod->across -= dx * (2.0 / 3.0) * chord * root;
        rod->area += dx * 2.0 * root / rod->s;
    }
}

// The capsule from lo to hi, split where the surface starts or stops
// cutting the discs. cap as above, NULL between the balls.
static void AddStretch(Rod* rod, double lo, double hi, const double* cap)
{
    double split[2] = {lo, lo};
    if (cap != NULL)
    {
        double e = rod->e + rod->c * *cap;
        double root = rod->s * sqrt(MaxD((rod->r - e) * (rod->r + e), 0.0));
        split[0] = *cap - e * rod->c - root;
        split[1] = *cap - e * rod->c + root;
    }
    else if (rod->c != 0.0)
    {
        double x0 = (-rod->e - rod->s * rod->r) / rod->c;
        double x1 = (-rod->e + rod->s * rod->r) / rod->c;
        split[0] = MinD(x0, x1);
        split[1] = MaxD(x0, x1);
    }
    double at[4] = {lo, MinD(MaxD(split[0], lo), hi), MinD(MaxD(split[1], lo), hi), hi};
    for (int32_t i = 0; i < 3; ++i)
    {
        double a = at[i];
        double b = at[i + 1];
        if (!(b > a))
        {
            continue;
        }
        double m = 0.5 * (a + b);
        double t = -(rod->e + rod->c * m);
        double reach = rod->s * sqrt(DiscSquared(rod, m, cap != NULL ? *cap : m));
        if (t >= reach)
        {
            AddWetStretch(rod, a, b, cap);
        }
        else if (t > -reach)
        {
            AddCutStretch(rod, a, b, cap);
        }
    }
}

// A capsule that stands upright on the surface, up to its height x.
static void AddUpright(Rod* rod, double x)
{
    double left = -rod->half;
    double right = rod->half;
    AddWetStretch(rod, left - rod->r, MinD(x, left), &left);
    if (x > left)
    {
        AddWetStretch(rod, left, MinD(x, right), NULL);
    }
    if (x > right)
    {
        AddWetStretch(rod, right, x, &right);
    }
    double cap = MinD(MaxD(x, left), right);
    rod->area = PI * DiscSquared(rod, x, cap);
}

// axis is the core's unit direction, half half its length.
static Answer AskCapsule(double r, double half, m3Pos3 axis, const Cut* surface)
{
    double volume = PI * r * r * (2.0 * half + 4.0 / 3.0 * r);
    Moments whole = {volume, {0.0, 0.0, 0.0}};
    Moments below = {0.0, {0.0, 0.0, 0.0}};
    double c = Dot(surface->normal, axis);
    if (c < 0.0)
    {
        axis = MulAdd((m3Pos3){0.0, 0.0, 0.0}, -1.0, axis);
        c = -c;
    }
    double e = -surface->offset;
    if (e >= c * half + r)
    {
        return Settle(below, whole, 0.0);
    }
    if (e <= -(c * half + r))
    {
        return Settle(whole, whole, 0.0);
    }
    m3Pos3 across = MulAdd(surface->normal, -c, axis);
    double s = sqrt(Dot(across, across));
    Rod rod = {r, half, e, c, s, 0.0, 0.0, 0.0, 0.0};
    if (s < 1.0e-6)
    {
        AddUpright(&rod, MinD(MaxD(-e / c, -half - r), half + r));
        below.volume = rod.volume;
        below.first = MulAdd(below.first, rod.along, axis);
        return Settle(below, whole, rod.area);
    }
    double left = -half;
    AddStretch(&rod, -half - r, -half, &left);
    AddStretch(&rod, -half, half, NULL);
    AddStretch(&rod, half, half + r, &half);
    below.volume = rod.volume;
    below.first = MulAdd(MulAdd(below.first, rod.along, axis), rod.across / s, across);
    return Settle(below, whole, rod.area);
}

// What of the call is wrong, or m3_success with the directions at unit
// length.
static m3Result CheckQuestion(m3Pos3 surface, m3Vec3 up, const m3Slab* slab, m3Pos3* upOut,
                              m3Pos3* axisOut)
{
    m3Result result = m3BothChecks(m3CheckPosition(surface), m3CheckWithinV3(up, FLT_MAX));
    if (slab != NULL)
    {
        result = m3BothChecks(result, m3CheckPosition(slab->origin));
        result = m3BothChecks(result, m3CheckWithinV3(slab->axis, FLT_MAX));
        result = m3BothChecks(result, m3CheckWithin(slab->low, FLT_MAX));
        result = m3BothChecks(result, m3CheckWithin(slab->high, FLT_MAX));
    }
    if (result != m3_success)
    {
        return result;
    }
    bool holds =
        Unit(up, upOut) && (slab == NULL || (Unit(slab->axis, axisOut) && slab->low <= slab->high));
    return m3CheckValid(holds);
}

// The cut that keeps what lies up to `height` along a unit direction from
// a point, seen from `center` in the frame q turns out of.
static Cut MakeCut(m3Pos3 point, m3Pos3 direction, double height, m3Pos3 center, m3Quat q)
{
    return (Cut){Rotate(q, -1.0, direction), Dot(direction, Sub(point, center)) + height};
}

static M3_NOINLINE m3Result SubmergedWorker(const m3World* world, m3ShapeId shape, m3Pos3 surface,
                                            m3Vec3 up, const m3Slab* slab, m3SubmergedPart* partOut)
{
    if (partOut != NULL)
    {
        memset(partOut, 0, sizeof(*partOut));
    }
    int32_t slot = m3ShapeSlot(world, shape);
    if (partOut == NULL || slot < 0)
    {
        return m3Refuse(world,
                        partOut == NULL ? m3_errorInvalid : m3MissingId(world, shape.index1));
    }
    uint8_t type = world->shapes.shapeType[slot];
    bool isHull = type == (uint8_t)m3_hullShape;
    if (!isHull &&
        (slab != NULL || (type != (uint8_t)m3_sphereShape && type != (uint8_t)m3_capsuleShape)))
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    m3Pos3 upward = {0.0, 0.0, 0.0};
    m3Pos3 axis = {0.0, 0.0, 0.0};
    m3Result refusal = CheckQuestion(surface, up, slab, &upward, &axis);
    if (refusal != m3_success)
    {
        return m3Refuse(world, refusal);
    }
    m3Transform xf = m3ShapeWorldTransform(world, slot);
    const m3ShapeGeom* geom = &world->shapes.shapeGeom[slot];
    const m3HullData* hull =
        isHull ? &world->hulls.hullData[world->shapes.shapeHullIndex[slot]] : NULL;
    m3Pos3 p1 = Widen(geom->v);
    m3Pos3 p2 = type == (uint8_t)m3_capsuleShape ? Widen(geom->v2) : p1;
    m3Pos3 local = isHull ? Widen(hull->unitCom) : MulAdd(p1, 0.5, Sub(p2, p1));
    m3Pos3 center = MulAdd(xf.p, 1.0, Rotate(xf.q, 1.0, local));
    Question q;
    memset(&q, 0, sizeof(q));
    q.surface = MakeCut(surface, upward, 0.0, center, xf.q);
    if (slab != NULL)
    {
        q.hasSlab = true;
        m3Pos3 back = MulAdd((m3Pos3){0.0, 0.0, 0.0}, -1.0, axis);
        q.slab[0] = MakeCut(slab->origin, back, -(double)slab->low, center, xf.q);
        q.slab[1] = MakeCut(slab->origin, axis, (double)slab->high, center, xf.q);
    }
    Answer a;
    m3Pos3 core = Sub(p2, p1);
    double length = sqrt(Dot(core, core));
    if (isHull)
    {
        a = AskHull(hull, &q);
    }
    else if (length > 0.0)
    {
        core = MulAdd((m3Pos3){0.0, 0.0, 0.0}, 1.0 / length, core);
        a = AskCapsule((double)geom->s, 0.5 * length, core, &q.surface);
    }
    else
    {
        a = AskSphere((double)geom->s, &q.surface);
    }
    partOut->volume = (float)a.volume;
    partOut->wholeVolume = (float)a.whole;
    partOut->area = (float)a.area;
    partOut->center = MulAdd(center, 1.0, Rotate(xf.q, 1.0, a.center));
    return m3_success;
}

m3Result m3Shape_GetSubmergedPart(const m3World* world, m3ShapeId shape, m3Pos3 surface, m3Vec3 up,
                                  const m3Slab* slab, m3SubmergedPart* partOut)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = SubmergedWorker(world, shape, surface, up, slab, partOut);
    m3FloatEnvLeave(env);
    return result;
}
