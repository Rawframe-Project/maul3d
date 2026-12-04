// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Closest-hit ray casting. The world cast localizes the
// double origin per shape (the hybrid precision pattern), runs an
// analytic kernel per shape family in the body frame, and keeps the
// smallest fraction with ties to the lower shape index. Candidates
// come from the tree via the ray's bounding box plus the dedicated
// plane and nothing-else passes; a descending ray traversal is a
// performance refinement that joins the BVH work when profiles ask.
// Front faces only, everywhere: winding is a contract.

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
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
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
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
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
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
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
// front-facing planes, exit on back-facing); classic slab logic.
static m3RayLocalHit RayHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull)
{
    m3RayLocalHit out = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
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
    if (!haveEnter)
    {
        return out; // started inside: no front-face hit
    }
    out.fraction = tEnter;
    out.normal = enterNormal;
    out.hit = 1;
    return out;
}

// Mesh: bounded per-triangle scan, front faces only.
// Ray versus the merged-box surface: slab clip per candidate box,
// front faces only, a ray starting inside reports a miss (the ray
// contract; ask point-inside for containment). Ascending candidates
// keep tie winners at the lowest box index.
static m3RayLocalHit RayVoxel(m3Vec3 o, m3Vec3 d, const m3VoxelSurface* surface, float cellSize)
{
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
    m3Vec3 end = m3Add3(o, d);
    m3Vec3 blo = {m3MinF(o.x, end.x), m3MinF(o.y, end.y), m3MinF(o.z, end.z)};
    m3Vec3 bhi = {m3MaxF(o.x, end.x), m3MaxF(o.y, end.y), m3MaxF(o.z, end.z)};
    m3MeshBvhHits gather;
    m3MeshBvhGather(&surface->bvh, blo, bhi, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 lo;
        m3Vec3 hi;
        m3VoxelBoxBounds(surface, cellSize, g, &lo, &hi);
        float tEnter = 0.0f;
        float tExit = 1.0f;
        int32_t enterAxis = -1;
        float enterSign = 0.0f;
        bool miss = false;
        for (int32_t k = 0; k < 3 && !miss; ++k)
        {
            float ok = k == 0 ? o.x : (k == 1 ? o.y : o.z);
            float dk = k == 0 ? d.x : (k == 1 ? d.y : d.z);
            float lok = k == 0 ? lo.x : (k == 1 ? lo.y : lo.z);
            float hik = k == 0 ? hi.x : (k == 1 ? hi.y : hi.z);
            if (dk == 0.0f)
            {
                if (ok < lok || ok > hik)
                {
                    miss = true;
                }
                continue;
            }
            float t1 = (lok - ok) / dk;
            float t2 = (hik - ok) / dk;
            float sign = -1.0f;
            if (t1 > t2)
            {
                float tmp = t1;
                t1 = t2;
                t2 = tmp;
                sign = 1.0f;
            }
            if (t1 > tEnter)
            {
                tEnter = t1;
                enterAxis = k;
                enterSign = sign;
            }
            tExit = m3MinF(tExit, t2);
        }
        if (miss || tEnter > tExit || enterAxis < 0)
        {
            continue; // no entry face inside [0, 1]: a ray born
                      // inside the box has no front face to hit
        }
        if (best.hit && tEnter >= best.fraction)
        {
            continue;
        }
        m3Vec3 n = {0.0f, 0.0f, 0.0f};
        if (enterAxis == 0)
        {
            n.x = enterSign;
        }
        else if (enterAxis == 1)
        {
            n.y = enterSign;
        }
        else
        {
            n.z = enterSign;
        }
        best.hit = 1;
        best.fraction = tEnter;
        best.normal = n;
    }
    return best;
}

static m3RayLocalHit RayMesh(m3Vec3 o, m3Vec3 d, const m3MeshData* mesh, const m3MeshBvh* bvh)
{
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
    // Segment box gather: a hit point lies on the segment and
    // in the triangle, so it lies in both boxes; the pruned set is a
    // safe superset and ascending order keeps tie winners identical.
    m3Vec3 end = m3Add3(o, d);
    m3Vec3 blo = {m3MinF(o.x, end.x), m3MinF(o.y, end.y), m3MinF(o.z, end.z)};
    m3Vec3 bhi = {m3MaxF(o.x, end.x), m3MaxF(o.y, end.y), m3MaxF(o.z, end.z)};
    m3MeshBvhHits gather;
    m3MeshBvhGather(bvh, blo, bhi, &gather);
    for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
    {
        m3Vec3 a = mesh->vertices[mesh->indices[3 * t + 0]];
        m3Vec3 b = mesh->vertices[mesh->indices[3 * t + 1]];
        m3Vec3 c = mesh->vertices[mesh->indices[3 * t + 2]];
        m3Vec3 e1 = m3Sub3(b, a);
        m3Vec3 e2 = m3Sub3(c, a);
        m3Vec3 n = m3Cross3(e1, e2);
        float denom = m3Dot3(n, d);
        if (denom >= 0.0f)
        {
            continue; // back face or parallel
        }
        float dist = m3Dot3(n, m3Sub3(o, a));
        float tHit = dist / -denom; // denom < 0: tHit >= 0 when o is in front
        if (tHit < 0.0f || tHit > 1.0f)
        {
            continue;
        }
        if (best.hit && tHit >= best.fraction)
        {
            continue;
        }
        // Inside test via edge cross products.
        m3Vec3 p = m3Add3(o, m3MulSV3(tHit, d));
        m3Vec3 ap = m3Sub3(p, a);
        m3Vec3 bp = m3Sub3(p, b);
        m3Vec3 cp = m3Sub3(p, c);
        if (m3Dot3(m3Cross3(e1, ap), n) < 0.0f || m3Dot3(m3Cross3(m3Sub3(c, b), bp), n) < 0.0f ||
            m3Dot3(m3Cross3(m3Sub3(a, c), cp), n) < 0.0f)
        {
            continue;
        }
        best.fraction = tHit;
        best.normal = m3Normalize3(n);
        best.hit = 1;
        best.material = mesh->triMaterials[t];
    }
    return best;
}

static m3RayLocalHit RayHeightField(m3Vec3 o, m3Vec3 d, const m3HeightFieldData* hf)
{
    // Cell-span scan: the segment's XZ box picks the cells;
    // each contributes its two parity triangles to the same
    // front-face test the mesh path runs. A long diagonal ray
    // scans its whole span box, which is simple and deterministic.
    m3RayLocalHit best = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
    m3Vec3 end = m3Add3(o, d);
    float inv = 1.0f / hf->cellSize;
    int32_t cx0 = m3CellFromF(floorf(m3MinF(o.x, end.x) * inv), 2.0e9f);
    int32_t cx1 = m3CellFromF(floorf(m3MaxF(o.x, end.x) * inv), -2.0e9f);
    int32_t cz0 = m3CellFromF(floorf(m3MinF(o.z, end.z) * inv), 2.0e9f);
    int32_t cz1 = m3CellFromF(floorf(m3MaxF(o.z, end.z) * inv), -2.0e9f);
    cx0 = cx0 < 0 ? 0 : cx0;
    cz0 = cz0 < 0 ? 0 : cz0;
    cx1 = cx1 > hf->nx - 2 ? hf->nx - 2 : cx1;
    cz1 = cz1 > hf->nz - 2 ? hf->nz - 2 : cz1;
    for (int32_t cz = cz0; cz <= cz1; ++cz)
    {
        for (int32_t cx = cx0; cx <= cx1; ++cx)
        {
            if (!m3HeightFieldCellOpen(hf, cx, cz))
            {
                continue; // a hole: the ray passes
            }
            m3Vec3 cell[2][3];
            m3HeightFieldCellTris(hf, cx, cz, cell);
            for (int32_t t = 0; t < 2; ++t)
            {
                m3Vec3 a = cell[t][0];
                m3Vec3 b = cell[t][1];
                m3Vec3 c = cell[t][2];
                m3Vec3 e1 = m3Sub3(b, a);
                m3Vec3 e2 = m3Sub3(c, a);
                m3Vec3 n = m3Cross3(e1, e2);
                float denom = m3Dot3(n, d);
                if (denom >= 0.0f)
                {
                    continue;
                }
                float dist = m3Dot3(n, m3Sub3(o, a));
                float tHit = dist / -denom;
                if (tHit < 0.0f || tHit > 1.0f)
                {
                    continue;
                }
                if (best.hit && tHit >= best.fraction)
                {
                    continue;
                }
                m3Vec3 pnt = m3Add3(o, m3MulSV3(tHit, d));
                m3Vec3 ap = m3Sub3(pnt, a);
                m3Vec3 bp = m3Sub3(pnt, b);
                m3Vec3 cp = m3Sub3(pnt, c);
                if (m3Dot3(m3Cross3(e1, ap), n) < 0.0f ||
                    m3Dot3(m3Cross3(m3Sub3(c, b), bp), n) < 0.0f ||
                    m3Dot3(m3Cross3(m3Sub3(a, c), cp), n) < 0.0f)
                {
                    continue;
                }
                best.fraction = tHit;
                best.normal = m3Normalize3(n);
                best.hit = 1;
                best.material = hf->materialCount > 0 ? m3HeightFieldCellByte(hf, cx, cz) : 0;
            }
        }
    }
    return best;
}

typedef struct m3RayCastContext
{
    const m3World* world;
    m3Pos3 origin;
    m3Vec3 translation;
    m3CastResult best;
    int32_t bestShape;
    int32_t ignoreBody;   // -1 none: the suspension casts' self filter
    m3QueryFilter filter; // The query behaves like a shape
} m3RayCastContext;

static void RayTestShape(m3RayCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    int32_t body = world->shapes.shapeBody[shape];
    if (body == ctx->ignoreBody)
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

    m3RayLocalHit local = {0.0f, {0.0f, 0.0f, 0.0f}, 0, 0};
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
        local = RayHull(o, d, &world->hulls.hullData[world->shapes.shapeHullIndex[shape]]);
    }
    else if (type == (uint8_t)m3_meshShape)
    {
        local = RayMesh(o, d, &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]],
                        &world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]]);
    }
    else if (type == (uint8_t)m3_heightFieldShape)
    {
        local =
            RayHeightField(o, d, &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]]);
    }
    else if (type == (uint8_t)m3_voxelChunkShape)
    {
        local = RayVoxel(o, d, &world->voxels.voxelSurface[world->shapes.shapeVoxelIndex[shape]],
                         world->voxels.voxelData[world->shapes.shapeVoxelIndex[shape]].cellSize);
    }
    else if (type == (uint8_t)m3_planeShape)
    {
        m3Vec3 n = world->shapes.shapeGeom[shape].v;
        float dist = m3Dot3(n, o) - world->shapes.shapeGeom[shape].s;
        float denom = m3Dot3(n, d);
        if (dist >= 0.0f && denom < 0.0f)
        {
            float t = -dist / denom;
            if (t >= 0.0f && t <= 1.0f)
            {
                local.fraction = t;
                local.normal = n;
                local.hit = 1;
            }
        }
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
    ctx->best.hit = true;
    ctx->best.fraction = local.fraction;
    ctx->best.normal = m3RotateVec3(xf->q, local.normal);
    ctx->best.point.x = ctx->origin.x + (double)(local.fraction * ctx->translation.x);
    ctx->best.point.y = ctx->origin.y + (double)(local.fraction * ctx->translation.y);
    ctx->best.point.z = ctx->origin.z + (double)(local.fraction * ctx->translation.z);
    ctx->best.shapeId = (m3ShapeId){shape + 1, world->shapes.shapePool.generations[shape]};
    ctx->best.material = local.material;
    ctx->bestShape = shape;
}

// The single-shape test as an internal hook (the multi-hit query in
// query.c walks candidates itself and reuses this).
m3CastResult m3RayTestOneShape(const m3World* world, int32_t shape, m3Pos3 origin,
                               m3Vec3 translation)
{
    m3RayCastContext ctx;
    memset(&ctx, 0, sizeof(ctx));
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

m3CastResult m3RayClosestFiltered(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                                  int32_t ignoreBody, m3QueryFilter filter)
{
    m3RayCastContext ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.ignoreBody = ignoreBody;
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

m3CastResult m3RayClosestExcept(m3World* world, m3Pos3 origin, m3Vec3 translation,
                                int32_t ignoreBody)
{
    return m3RayClosestFiltered(world, origin, translation, ignoreBody, m3DefaultQueryFilter());
}

m3CastResult m3RayClosestInternal(m3World* world, m3Pos3 origin, m3Vec3 translation)
{
    return m3RayClosestFiltered(world, origin, translation, -1, m3DefaultQueryFilter());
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
