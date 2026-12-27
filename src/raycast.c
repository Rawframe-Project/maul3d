// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box3D)
// Dirk Gregorius contributed portions of Box3D's code
//
// Closest-hit ray casting. The world cast localizes the
// double origin per shape (the hybrid precision pattern), runs an
// analytic kernel per shape family in the body frame, and keeps the
// smallest fraction with ties to the lower shape index. Candidates
// come from the tree via the ray's bounding box plus the dedicated
// plane and nothing-else passes; a descending ray traversal is a
// performance refinement that joins the BVH work when profiles ask.
// Front faces only, everywhere: winding is a contract.
//
// Altered from Box3D's sphere.c and hull.c.
// Theirs: the steps against a sphere, by the closest approach, and against a hull, face by
// face.
// Ours: capsules, voxels, triangles and height fields, rays that are long or start far
// away, and front faces only.
// Their license is in LICENSES/MIT-box3d.txt.

#include "raycast.h"

#include "fpenv.h"
#include "misuse.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

typedef struct m3RayLocalHit
{
    float fraction; // along the full translation
    m3Vec3 normal;  // body frame
    int hit;
    int32_t material; // a mesh triangle's material group, else 0
    int32_t element;  // the mesh triangle or height field cell, else -1
} m3RayLocalHit;

// A circle about a center, in a plane that holds the ray, met in the
// ray's own terms: the ray's unit direction u, the distance along it to
// the point of closest approach, and that point's offset q from the
// center. The hit lies sqrt(r^2 - q.q) before it. The quadratic
// b^2 - a c would subtract two products of the ray's length and its
// distance, which cancel from about 1e4 m and overflow from about 1e19
// m; here a far or long ray loses no more than the float position of its
// origin does, and the normal comes from q, which is small near a hit.
// A ray along a coordinate axis rounds q only at q's own small size. Any
// other takes into q roundings the size of |m| FLT_EPSILON: m's own,
// from the double origin to floats and into the shape's frame, and the
// float path's, u's rounding from d times along and the rounding of the
// product along u. Each is a fraction of |m| FLT_EPSILON; the diagonal
// far-ray test measures their sum at about one and holds it under 2,
// and the normal carries it over the radius: about 1e-3 at 1e4 m from a
// unit sphere.
// m is the origin's offset from the center and d the translation, both
// in that plane; the hit's offset from the center is written to offset.
// maul2d casts at circles in the same form.
static m3RayLocalHit RayCircle(m3Vec3 m, m3Vec3 d, float radius, m3Vec3* offsetOut)
{
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    // The direction scaled by its largest component first, so no square
    // of the translation overflows.
    float scale = m3MaxF(m3AbsF(d.x), m3MaxF(m3AbsF(d.y), m3AbsF(d.z)));
    if (!(scale > 0.0f))
    {
        return out; // no motion
    }
    m3Vec3 e = m3MulSV3(1.0f / scale, d);
    float length = sqrtf(m3Dot3(e, e));
    m3Vec3 u = m3MulSV3(1.0f / length, e);
    float along = m3Dot3(m, u);
    if (!(along < 0.0f))
    {
        return out; // moving away
    }
    m3Vec3 q = m3Sub3(m, m3MulSV3(along, u));
    float h2 = radius * radius - m3Dot3(q, q);
    if (!(h2 >= 0.0f))
    {
        return out; // passing by
    }
    float h = sqrtf(h2);
    // The origin lies outside, so the root is not negative but for
    // rounding.
    float root = m3MaxF(-along - h, 0.0f);
    float t = root / scale / length;
    if (!(t <= 1.0f))
    {
        return out;
    }
    m3Vec3 offset = m3Sub3(q, m3MulSV3(h, u));
    float n = m3Length3(offset);
    out.fraction = t;
    out.normal = n > 0.0f ? m3MulSV3(1.0f / n, offset) : (m3Vec3){0.0f, 0.0f, 0.0f};
    out.hit = 1;
    *offsetOut = offset;
    return out;
}

// Sphere: the ray's circle in the plane through the center and the ray.
// A ray that starts inside or on the surface has no front-face hit.
static m3RayLocalHit RaySphere(m3Vec3 o, m3Vec3 d, m3Vec3 center, float radius)
{
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    m3Vec3 m = m3Sub3(o, center);
    if (m3Dot3(m, m) <= radius * radius)
    {
        return out; // inside OR on the surface: no front-face hit
    }
    m3Vec3 offset;
    return RayCircle(m, d, radius, &offset);
}

// Capsule: the infinite cylinder about the segment plus both cap
// spheres; smallest valid root wins. The cylinder is the ray's circle in
// the plane across the axis, kept between the cap planes.
static m3RayLocalHit RayCapsule(m3Vec3 o, m3Vec3 d, m3Vec3 p1, m3Vec3 p2, float radius)
{
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    m3Vec3 axis = m3Sub3(p2, p1);
    float axisLen2 = m3Dot3(axis, axis);

    // Cylinder part: components perpendicular to the axis.
    if (axisLen2 > 0.0f)
    {
        m3Vec3 m = m3Sub3(o, p1);
        float md = m3Dot3(m, axis);
        float dd = m3Dot3(d, axis);
        m3Vec3 mPerp = m3Sub3(m, m3MulSV3(md / axisLen2, axis));
        m3Vec3 dPerp = m3Sub3(d, m3MulSV3(dd / axisLen2, axis));
        if (m3Dot3(mPerp, mPerp) > radius * radius)
        {
            m3Vec3 offset;
            m3RayLocalHit side = RayCircle(mPerp, dPerp, radius, &offset);
            // Accept only between the cap planes.
            float s = md + side.fraction * dd;
            if (side.hit && s >= 0.0f && s <= axisLen2)
            {
                best = side;
            }
        }
    }

    // Cap spheres.
    m3RayLocalHit cap1 = RaySphere(o, d, p1, radius);
    if (cap1.hit && (!best.hit || cap1.fraction < best.fraction))
    {
        best = cap1;
    }
    m3RayLocalHit cap2 = RaySphere(o, d, p2, radius);
    if (cap2.hit && (!best.hit || cap2.fraction < best.fraction))
    {
        best = cap2;
    }
    return best;
}

// Convex hull: clip the ray against every face plane (enter on
// front-facing planes, exit on back-facing); classic slab logic. A ray
// that begins inside enters by the face it is least far behind, when that
// is within the margin.
static m3RayLocalHit RayHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float margin)
{
    float nearest = margin > 0.0f ? margin : -1.0f;
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    float tEnter = 0.0f;
    float tExit = 1.0f;
    m3Vec3 enterNormal = {0.0f, 0.0f, 0.0f};
    int haveEnter = 0;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        m3Vec3 n = hull->faceNormals[f];
        float dist = m3Dot3(n, o) - hull->faceOffsets[f];
        float denom = m3Dot3(n, d);
        if (denom == 0.0f)
        {
            if (dist > 0.0f)
            {
                return out; // parallel and outside this face: miss
            }
            continue;
        }
        float t = -dist / denom;
        if (denom < 0.0f)
        {
            if (!haveEnter && dist <= 0.0f && -dist <= nearest)
            {
                nearest = -dist;
                enterNormal = n;
            }
            // Entering through this plane.
            if (t > tEnter)
            {
                tEnter = t;
                enterNormal = n;
                haveEnter = 1;
            }
        }
        else
        {
            // Exiting through this plane.
            tExit = m3MinF(tExit, t);
        }
        if (tEnter > tExit)
        {
            return out;
        }
    }
    if (!haveEnter && !(nearest >= 0.0f && m3Dot3(enterNormal, enterNormal) > 0.0f))
    {
        return out; // started inside: no front-face hit
    }
    out.fraction = tEnter;
    out.normal = enterNormal;
    out.hit = 1;
    return out;
}

// How far rounding can move a point of a ray in a shape's frame, in
// meters: the origin rounds into the frame, and a vertex into the plane a
// TriangleRay sees, each by a few units in the last place of the sizes in
// play. extent is the largest coordinate of the surface.
static float RaySlack(m3Vec3 o, float extent)
{
    float size = extent + m3MaxF(m3AbsF(o.x), m3MaxF(m3AbsF(o.y), m3AbsF(o.z)));
    return 4.0f * FLT_EPSILON * size;
}

// A coordinate on the border of a grid, 0 or end, moved outward by the
// slack. A neighbor's frame rounds the same ray another way, and without
// this a ray could pass between the two. Callers hold the slack to a
// quarter of a cell.
static float WidenBorder(float v, float end, float slack)
{
    return v == 0.0f ? -slack : (v == end ? end + slack : v);
}

static float Component(m3Vec3 v, int32_t axis)
{
    return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
}

static m3Vec3 AxisNormal(int32_t axis, float sign)
{
    return (m3Vec3){axis == 0 ? sign : 0.0f, axis == 1 ? sign : 0.0f, axis == 2 ? sign : 0.0f};
}

// How a ray crosses a box, one axis after the other.
typedef struct BoxCrossing
{
    float enter; // fractions along the ray
    float leave;
    float nearest; // how far behind a face the ray may begin
    bool entered;
    m3Vec3 normal; // of the face it enters by
} BoxCrossing;

// One axis: the ray goes from from by along between the box's faces lo and
// hi, and leaves at the wide ones. False when it stays outside.
M3_NODISCARD static bool CrossAxis(BoxCrossing* cross, int32_t axis, float from, float along,
                                   const float faces[2], const float wide[2])
{
    if (along == 0.0f)
    {
        return from >= wide[0] && from <= wide[1];
    }
    bool up = along > 0.0f;
    float face = up ? faces[0] : faces[1];
    float behind = up ? from - face : face - from;
    float t = (face - from) / along;
    bool within = cross->enter == 0.0f && behind >= 0.0f && behind <= cross->nearest;
    if (within || t > cross->enter)
    {
        cross->nearest = within ? behind : cross->nearest;
        cross->enter = within ? 0.0f : t;
        cross->entered = true;
        cross->normal = AxisNormal(axis, up ? -1.0f : 1.0f);
    }
    cross->leave = m3MinF(cross->leave, ((up ? wide[1] : wide[0]) - from) / along);
    return true;
}

// A ray against one box of a voxel chunk, size meters wide: keeps the hit
// on the face it enters by when it comes before the best so far. The ray
// leaves the box past the chunk's border by the slack, so a chunk beside
// it takes over in time. A ray that begins inside enters by the face it is
// least far behind, when that is within the margin.
static void RayBox(m3Vec3 o, m3Vec3 d, m3Vec3 lo, m3Vec3 hi, float size, float slack, float margin,
                   m3RayLocalHit* best)
{
    BoxCrossing cross = {0.0f, 1.0f, margin > 0.0f ? margin : -1.0f, false, {0.0f, 0.0f, 0.0f}};
    for (int32_t k = 0; k < 3; ++k)
    {
        const float faces[2] = {Component(lo, k), Component(hi, k)};
        const float wide[2] = {WidenBorder(faces[0], size, slack),
                               WidenBorder(faces[1], size, slack)};
        if (!CrossAxis(&cross, k, Component(o, k), Component(d, k), faces, wide))
        {
            return;
        }
    }
    // No entry face inside [0, 1]: a ray born inside the box has no front
    // face to hit.
    if (!cross.entered || cross.enter > cross.leave || (best->hit && cross.enter >= best->fraction))
    {
        return;
    }
    best->hit = 1;
    best->fraction = cross.enter;
    best->normal = cross.normal;
}

// Ray versus the merged-box surface: slab clip per candidate box,
// front faces only, a ray starting inside reports a miss (the ray
// contract; ask point-inside for containment). Ascending candidates
// keep tie winners at the lowest box index.
static m3RayLocalHit RayVoxel(m3Vec3 o, m3Vec3 d, const m3VoxelSurface* surface, float cellSize,
                              float margin)
{
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    float size = (float)M3_VOXEL_DIM * cellSize;
    float slack = RaySlack(o, size);
    m3SurfacePath path = {o, m3Add3(o, d), 2.0f * slack + margin, 1.0f};
    slack = m3MinF(slack, 0.25f * cellSize);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&surface->bvh, &path, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 lo;
        m3Vec3 hi;
        m3VoxelBoxBounds(surface, cellSize, g, &lo, &hi);
        RayBox(o, d, lo, hi, size, slack, margin, &best);
    }
    return best;
}

// A ray against triangles, watertight (Woop, Benthin and Wald, 2013): seen
// along the ray, each vertex is one point of a plane and the ray is the
// origin. The point comes from the vertex and the ray alone, rounded to
// floats, so triangles that share a vertex place it at the same bits, and
// the side of an edge the origin lies on is exact, a difference of two
// products of floats in double. Triangles that share an edge so agree on
// it, and each takes the edge as its own: no ray passes between them.
typedef struct TriangleRay
{
    m3Vec3 origin;
    int32_t axis[3]; // the plane's two axes, then the ray's longest one
    double shear[2]; // the ray's travel along the plane's axes per unit along its own
    double along;    // the translation along the ray's own axis
    m3Vec3 path;     // the translation
    float margin;    // how far behind a face the ray may begin, in meters
} TriangleRay;

static TriangleRay MakeTriangleRay(m3Vec3 o, m3Vec3 d, float margin)
{
    TriangleRay ray;
    ray.origin = o;
    ray.path = d;
    ray.margin = margin;
    m3Vec3 size = {m3AbsF(d.x), m3AbsF(d.y), m3AbsF(d.z)};
    int32_t k = size.x > size.y ? (size.x > size.z ? 0 : 2) : (size.y > size.z ? 1 : 2);
    // The plane's axes in the order that gives a front face a positive area.
    bool up = Component(d, k) > 0.0f;
    ray.axis[0] = up ? (k + 2) % 3 : (k + 1) % 3;
    ray.axis[1] = up ? (k + 1) % 3 : (k + 2) % 3;
    ray.axis[2] = k;
    ray.along = (double)Component(d, k);
    ray.shear[0] = (double)Component(d, ray.axis[0]) / ray.along;
    ray.shear[1] = (double)Component(d, ray.axis[1]) / ray.along;
    return ray;
}

typedef struct SeenVertex
{
    double x;
    double y;
    double depth;
} SeenVertex;

static SeenVertex SeeVertex(const TriangleRay* ray, m3Vec3 v)
{
    double depth =
        (double)Component(v, ray->axis[2]) - (double)Component(ray->origin, ray->axis[2]);
    double x = (double)Component(v, ray->axis[0]) - (double)Component(ray->origin, ray->axis[0]);
    double y = (double)Component(v, ray->axis[1]) - (double)Component(ray->origin, ray->axis[1]);
    return (SeenVertex){(double)(float)(x - ray->shear[0] * depth),
                        (double)(float)(y - ray->shear[1] * depth), depth};
}

// Twice the area between the ray and an edge from p to q, positive when the
// ray is on the inner side, and 0 when it is outside by at most widen.
static double EdgeWeight(SeenVertex p, SeenVertex q, double widen)
{
    double w = p.x * q.y - p.y * q.x;
    if (w >= 0.0 || widen == 0.0)
    {
        return w;
    }
    double dx = q.x - p.x;
    double dy = q.y - p.y;
    return w * w <= widen * widen * (dx * dx + dy * dy) ? 0.0 : w;
}

static float LargestOf(m3Vec3 v)
{
    return m3MaxF(m3AbsF(v.x), m3MaxF(m3AbsF(v.y), m3AbsF(v.z)));
}

// The width under which rounding decides a triangle's shape: how far its
// corners, rounded to floats, can lie off one line. Its own coordinates
// set it, so a small triangle in a wide mesh keeps its area.
static float ThinWidth(m3Vec3 a, m3Vec3 b, m3Vec3 c)
{
    return 2.0f * FLT_EPSILON * m3MaxF(LargestOf(a), m3MaxF(LargestOf(b), LargestOf(c)));
}

// How far a triangle reaches over a thin one beside it: twice that one's
// width, as the plane of the ray can stretch it, and the rounding of its
// own corners into that plane.
static double ReachOver(m3Vec3 a, m3Vec3 b, m3Vec3 c, const SeenVertex seen[3])
{
    double farthest = 0.0;
    for (int32_t k = 0; k < 3; ++k)
    {
        double x = seen[k].x < 0.0 ? -seen[k].x : seen[k].x;
        double y = seen[k].y < 0.0 ? -seen[k].y : seen[k].y;
        farthest = x > farthest ? x : farthest;
        farthest = y > farthest ? y : farthest;
    }
    return 2.0 * (double)ThinWidth(a, b, c) + 2.0 * (double)FLT_EPSILON * farthest;
}

// Keeps the triangle's hit when it is a front face the ray meets, edges and
// corners included, before the best hit so far. With over, the ray may
// pass outside an edge by as much as a thin triangle there is wide.
M3_NODISCARD static bool RayTriangle(const TriangleRay* ray, m3Vec3 a, m3Vec3 b, m3Vec3 c,
                                     bool over, m3RayLocalHit* best)
{
    const SeenVertex seen[3] = {SeeVertex(ray, a), SeeVertex(ray, b), SeeVertex(ray, c)};
    double widen = over ? ReachOver(a, b, c, seen) : 0.0;
    double wa = EdgeWeight(seen[1], seen[2], widen);
    double wb = EdgeWeight(seen[2], seen[0], widen);
    double wc = EdgeWeight(seen[0], seen[1], widen);
    if (!(wa >= 0.0 && wb >= 0.0 && wc >= 0.0))
    {
        return false; // outside, or a back face
    }
    double area = wa + wb + wc;
    if (!(area > 0.0))
    {
        return false; // seen edge on
    }
    double depth = (wa * seen[0].depth + wb * seen[1].depth + wc * seen[2].depth) / area;
    float t = (float)(depth / ray->along);
    if (t < 0.0f && ray->margin > 0.0f)
    {
        m3Vec3 n = m3Normalize3(m3Cross3(m3Sub3(b, a), m3Sub3(c, a)));
        t = t * m3Dot3(n, ray->path) <= ray->margin ? 0.0f : t;
    }
    if (!(t >= 0.0f && t <= 1.0f) || (best->hit && t >= best->fraction))
    {
        return false;
    }
    best->fraction = t;
    best->normal = m3Normalize3(m3Cross3(m3Sub3(b, a), m3Sub3(c, a)));
    best->hit = 1;
    return true;
}

// The largest coordinate of a box.
static float BoxExtent(m3Vec3 lo, m3Vec3 hi)
{
    m3Vec3 far = {m3MaxF(m3AbsF(lo.x), m3AbsF(hi.x)), m3MaxF(m3AbsF(lo.y), m3AbsF(hi.y)),
                  m3MaxF(m3AbsF(lo.z), m3AbsF(hi.z))};
    return m3MaxF(far.x, m3MaxF(far.y, far.z));
}

// Whether a triangle has all its corners on one line but for rounding.
// Exporters close a T-junction with such a triangle.
M3_NODISCARD static bool ThinTriangle(m3Vec3 a, m3Vec3 b, m3Vec3 c)
{
    double width = (double)ThinWidth(a, b, c);
    const double u[3] = {(double)b.x - (double)a.x, (double)b.y - (double)a.y,
                         (double)b.z - (double)a.z};
    const double v[3] = {(double)c.x - (double)a.x, (double)c.y - (double)a.y,
                         (double)c.z - (double)a.z};
    double nx = u[1] * v[2] - u[2] * v[1];
    double ny = u[2] * v[0] - u[0] * v[2];
    double nz = u[0] * v[1] - u[1] * v[0];
    double uu = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    double vv = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    double uv = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    double ww = uu + vv - 2.0 * uv;
    double longest = uu > vv ? (uu > ww ? uu : ww) : (vv > ww ? vv : ww);
    return nx * nx + ny * ny + nz * nz <= width * width * longest;
}

// The gathered triangles, front faces only, in ascending order, so the
// lower triangle wins a tie. A thin one has no normal to give and only
// says so: true when one took the ray before the triangles tried so far.
M3_NODISCARD static bool RayTriangles(const TriangleRay* ray, const m3MeshData* mesh,
                                      const m3MeshBvhHits* gather, bool over, m3RayLocalHit* best)
{
    bool thinFirst = false;
    for (int32_t t = m3MeshBvhFirstHit(gather); t >= 0; t = m3MeshBvhNextHit(gather, t))
    {
        m3Vec3 a = mesh->vertices[mesh->indices[3 * t + 0]];
        m3Vec3 b = mesh->vertices[mesh->indices[3 * t + 1]];
        m3Vec3 c = mesh->vertices[mesh->indices[3 * t + 2]];
        m3RayLocalHit hit = *best;
        if (!RayTriangle(ray, a, b, c, over, &hit))
        {
            continue;
        }
        if (ThinTriangle(a, b, c))
        {
            thinFirst = true;
            continue;
        }
        *best = hit;
        best->material = mesh->triMaterials[t];
        best->element = t;
    }
    return thinFirst;
}

// Mesh: the triangles along the ray. Where a thin one takes it first, the
// triangles beside that one answer, each reaching over it, so the junction
// it closes stays closed.
static m3RayLocalHit RayMesh(m3Vec3 o, m3Vec3 d, const m3MeshData* mesh, const m3MeshBvh* bvh,
                             float margin)
{
    TriangleRay ray = MakeTriangleRay(o, d, margin);
    // The whole mesh sets only how wide the gather looks, no less than any
    // triangle reaches; each triangle answers by its own size.
    float slack = RaySlack(o, BoxExtent(bvh->rootLo, bvh->rootHi));
    m3SurfacePath path = {o, m3Add3(o, d), 4.0f * slack + margin, 1.0f};
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(bvh, &path, &gather);
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    if (RayTriangles(&ray, mesh, &gather, false, &best))
    {
        best = (m3RayLocalHit){0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
        (void)RayTriangles(&ray, mesh, &gather, true, &best);
    }
    return best;
}

// A ray over a height field: its path over the cells, cut at the best hit
// so far, and the cell being tried.
typedef struct FieldRay
{
    TriangleRay ray;
    const m3HeightFieldData* hf;
    m3SurfacePath path;
    float slack;
    int32_t cell;
    m3RayLocalHit best;
} FieldRay;

// One triangle of a cell, the field's border at 0 and its far end widened
// by the slack.
M3_NODISCARD static bool RayFieldTriangle(const m3Vec3 tri[3], void* context)
{
    FieldRay* field = (FieldRay*)context;
    const m3HeightFieldData* hf = field->hf;
    float endX = (float)(hf->nx - 1) * hf->cellSize;
    float endZ = (float)(hf->nz - 1) * hf->cellSize;
    m3Vec3 v[3];
    for (int32_t k = 0; k < 3; ++k)
    {
        v[k] = (m3Vec3){WidenBorder(tri[k].x, endX, field->slack), tri[k].y,
                        WidenBorder(tri[k].z, endZ, field->slack)};
    }
    if (RayTriangle(&field->ray, v[0], v[1], v[2], false, &field->best))
    {
        field->best.material = hf->materialCount > 0 ? hf->cellMaterials[field->cell] : 0;
        field->best.element = field->cell;
        field->path.until = field->best.fraction;
    }
    return true;
}

// Height field: the triangles of the cells along the ray, on either side
// of an edge it lies on, in ascending cell order. A hole lets it pass.
static m3RayLocalHit RayHeightField(m3Vec3 o, m3Vec3 d, const m3HeightFieldData* hf, float margin)
{
    m3Vec3 lo = {0.0f, hf->minHeight, 0.0f};
    m3Vec3 hi = {(float)(hf->nx - 1) * hf->cellSize, hf->maxHeight,
                 (float)(hf->nz - 1) * hf->cellSize};
    float slack = RaySlack(o, BoxExtent(lo, hi));
    FieldRay field = {.ray = MakeTriangleRay(o, d, margin), .hf = hf};
    field.path = (m3SurfacePath){o, m3Add3(o, d), 2.0f * slack + margin, 1.0f};
    field.slack = m3MinF(slack, 0.25f * hf->cellSize);
    m3HeightFieldVisitPath(hf, &field.path, RayFieldTriangle, &field, &field.cell);
    return field.best;
}

static m3RayLocalHit RayPlane(m3Vec3 o, m3Vec3 d, m3Vec3 n, float offset)
{
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    float dist = m3Dot3(n, o) - offset;
    float denom = m3Dot3(n, d);
    if (dist >= 0.0f && denom < 0.0f)
    {
        float t = -dist / denom;
        if (t >= 0.0f && t <= 1.0f)
        {
            out.fraction = t;
            out.normal = n;
            out.hit = 1;
        }
    }
    return out;
}

typedef struct m3RayCastContext
{
    const m3World* world;
    m3Pos3 origin;
    m3Vec3 translation;
    m3CastResult best;
    int32_t bestShape;
    int32_t ignoreBody;   // -1 none: the suspension casts' self filter
    bool pastSensors;     // a character's or a wheel's ray: sensors do not stop it
    float margin;         // how far behind a face the ray may begin: 0 for a cast
    m3QueryFilter filter; // The query behaves like a shape
} m3RayCastContext;

// Keeps a shape's hit as the cast's best.
static void KeepRay(m3RayCastContext* ctx, int32_t shape, const m3Transform* xf,
                    const m3RayLocalHit* local)
{
    ctx->best.hit = true;
    ctx->best.fraction = local->fraction;
    ctx->best.normal = m3RotateVec3(xf->q, local->normal);
    ctx->best.point.x = ctx->origin.x + (double)(local->fraction * ctx->translation.x);
    ctx->best.point.y = ctx->origin.y + (double)(local->fraction * ctx->translation.y);
    ctx->best.point.z = ctx->origin.z + (double)(local->fraction * ctx->translation.z);
    ctx->best.shapeId = (m3ShapeId){shape + 1, ctx->world->shapes.shapePool.generations[shape]};
    ctx->best.material = local->material;
    ctx->best.element = local->element;
    ctx->bestShape = shape;
}

static void RayTestShape(m3RayCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    int32_t body = world->shapes.shapeBody[shape];
    if (body == ctx->ignoreBody || (ctx->pastSensors && world->shapes.shapeSensor[shape] != 0))
    {
        return; // the caller's own body never blocks its ray
    }
    if (world->bodies.bodyEnabled[body] == 0)
    {
        return; // disabled bodies are invisible to rays
    }
    if (!m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                      world->shapes.shapeCategory[shape], world->shapes.shapeMask[shape]))
    {
        return; // filtered out
    }
    m3Transform xfS = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS;

    // Localize the double origin into the SHAPE frame.
    m3Vec3 rel = {(float)(ctx->origin.x - xf->p.x), (float)(ctx->origin.y - xf->p.y),
                  (float)(ctx->origin.z - xf->p.z)};
    m3Vec3 o = m3InvRotateVec3(xf->q, rel);
    m3Vec3 d = m3InvRotateVec3(xf->q, ctx->translation);

    // A margin takes the rounding of the origin into the frame with it.
    float margin = ctx->margin > 0.0f ? ctx->margin + RaySlack(o, 0.0f) : 0.0f;
    m3RayLocalHit local = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0, -1};
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_sphereShape)
    {
        local = RaySphere(o, d, world->shapes.shapeGeom[shape].v, world->shapes.shapeGeom[shape].s);
    }
    else if (type == (uint8_t)m3_capsuleShape)
    {
        local = RayCapsule(o, d, world->shapes.shapeGeom[shape].v,
                           world->shapes.shapeGeom[shape].v2, world->shapes.shapeGeom[shape].s);
    }
    else if (type == (uint8_t)m3_hullShape)
    {
        local = RayHull(o, d, m3ShapeHull(world, shape), margin);
    }
    else if (type == (uint8_t)m3_meshShape)
    {
        local = RayMesh(o, d, &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]],
                        &world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]], margin);
    }
    else if (type == (uint8_t)m3_heightFieldShape)
    {
        local = RayHeightField(o, d, &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]],
                               margin);
    }
    else if (type == (uint8_t)m3_voxelChunkShape)
    {
        local = RayVoxel(o, d, &world->voxels.voxelSurface[world->shapes.shapeVoxelIndex[shape]],
                         world->voxels.voxelData[world->shapes.shapeVoxelIndex[shape]].cellSize,
                         margin);
    }
    else if (type == (uint8_t)m3_planeShape)
    {
        local = RayPlane(o, d, world->shapes.shapeGeom[shape].v, world->shapes.shapeGeom[shape].s);
    }

    if (!local.hit)
    {
        return;
    }
    if (ctx->best.hit && (local.fraction > ctx->best.fraction ||
                          (local.fraction == ctx->best.fraction && shape >= ctx->bestShape)))
    {
        return; // farther, or the canonical lower-index tie loss
    }
    KeepRay(ctx, shape, xf, &local);
}

// The single-shape test as an internal hook (the multi-hit query in
// query.c walks candidates itself and reuses this).
m3CastResult m3RayTestOneShape(const m3World* world, int32_t shape, m3Pos3 origin,
                               m3Vec3 translation)
{
    return m3PathMeetsShape(world, shape, origin, translation, 0.0f);
}

m3CastResult m3PathMeetsShape(const m3World* world, int32_t shape, m3Pos3 origin,
                              m3Vec3 translation, float margin)
{
    m3RayCastContext ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.margin = margin;
    ctx.ignoreBody = -1;                 // zero after memset would ignore body slot 0
    ctx.filter = m3DefaultQueryFilter(); // zero after memset would filter everything
    ctx.best.fraction = 1.0f;
    ctx.world = world;
    ctx.origin = origin;
    ctx.translation = translation;
    ctx.bestShape = INT32_MAX;
    RayTestShape(&ctx, shape);
    return ctx.best;
}

M3_NODISCARD static bool RayQueryCallback(int32_t shape, void* userContext)
{
    RayTestShape((m3RayCastContext*)userContext, shape);
    return true;
}

static m3CastResult RayClosest(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                               int32_t ignoreBody, bool pastSensors, m3QueryFilter filter)
{
    m3RayCastContext ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.ignoreBody = ignoreBody;
    ctx.pastSensors = pastSensors;
    ctx.filter = filter;
    ctx.best.fraction = 1.0f;
    if (world == NULL || !m3FinitePos3(origin) ||
        !(translation.x >= -M3_CAST_LIMIT && translation.x <= M3_CAST_LIMIT) ||
        !(translation.y >= -M3_CAST_LIMIT && translation.y <= M3_CAST_LIMIT) ||
        !(translation.z >= -M3_CAST_LIMIT && translation.z <= M3_CAST_LIMIT))
    {
        m3Refuse(world, m3_errorInvalid); // non-finite, or past the float budget
        return ctx.best;
    }
    if (!(m3Dot3(translation, translation) > 0.0f))
    {
        return ctx.best; // a zero ray is a clean miss
    }
    ctx.world = world;
    ctx.origin = origin;
    ctx.translation = translation;
    ctx.bestShape = INT32_MAX;

    // Candidates: the tree under the ray's bounding box (a coarse
    // superset; the kernels decide), then the plane pass.
    double lo[3];
    double hi[3];
    double ex = origin.x + (double)translation.x;
    double ey = origin.y + (double)translation.y;
    double ez = origin.z + (double)translation.z;
    lo[0] = origin.x < ex ? origin.x : ex;
    lo[1] = origin.y < ey ? origin.y : ey;
    lo[2] = origin.z < ez ? origin.z : ez;
    hi[0] = origin.x > ex ? origin.x : ex;
    hi[1] = origin.y > ey ? origin.y : ey;
    hi[2] = origin.z > ez ? origin.z : ez;
    m3TreeQuery(&world->broadphase.tree, lo, hi, RayQueryCallback, &ctx);

    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        RayTestShape(&ctx, world->shapes.planeShapes[k]);
    }
    return ctx.best;
}

m3CastResult m3RayClosestFiltered(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                                  int32_t ignoreBody, m3QueryFilter filter)
{
    return RayClosest(world, origin, translation, ignoreBody, false, filter);
}

m3CastResult m3RayClosestExcept(m3World* world, m3Pos3 origin, m3Vec3 translation,
                                int32_t ignoreBody)
{
    return RayClosest(world, origin, translation, ignoreBody, true, m3DefaultQueryFilter());
}

M3_NODISCARD static M3_NOINLINE bool WorldCastRayClosestWorker(const m3World* world, m3Pos3 origin,
                                                               m3Vec3 translation,
                                                               m3QueryFilter filter,
                                                               m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    return m3TakeCastHit(m3RayClosestFiltered(world, origin, translation, -1, filter), hitOut);
}

bool m3World_CastRayClosest(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                            m3QueryFilter filter, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result = WorldCastRayClosestWorker(world, origin, translation, filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}
