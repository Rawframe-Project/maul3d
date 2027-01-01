// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shape casts: spheres, capsules, boxes and hulls swept through the
// world with the shared time-of-impact kernel, closest hit first.

#include "distance.h"
#include "fpenv.h"
#include "manifold.h"
#include "misuse.h"
#include "query.h"
#include "raycast.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

typedef struct m3ShapeCastContext
{
    const m3World* world;
    int32_t ignoreBody;                   // -1 none: the character excludes itself
    bool pastSensors;                     // a mover's cast: sensors do not stop it
    m3Pos3 base;                          // the cast start: TOI floats re-center here
    m3Vec3 castPoints[M3_HULL_MAX_VERTS]; // sphere 1, capsule 2,
                                          // box 8, hull up to 24
    int32_t castPointCount;
    float castRadius;
    m3Vec3 translation;
    float reach; // the cast's extent and m3SweepPad's margin
    m3CastResult best;
    int32_t bestShape;
    m3QueryFilter filter;
} m3ShapeCastContext;

// The piece of a shape that a cast struck: its material group, and the mesh
// triangle or height field cell it is.
typedef struct Piece
{
    int32_t material;
    int32_t element;
} Piece;

// A shape without triangles or cells of its own, or a voxel chunk's box.
static const Piece s_noPiece = {0, -1};

// Keeps a hit as the cast's best: the shape, its fraction and normal, and
// the piece struck.
static void KeepHit(m3ShapeCastContext* ctx, int32_t shape, float fraction, m3Vec3 normal,
                    Piece piece)
{
    ctx->best.hit = true;
    ctx->best.fraction = fraction;
    ctx->best.normal = normal;
    ctx->best.shapeId = (m3ShapeId){shape + 1, ctx->world->shapes.shapePool.generations[shape]};
    ctx->best.material = piece.material;
    ctx->best.element = piece.element;
    ctx->bestShape = shape;
}

// The farthest point of a proxy from its origin.
static float Farthest(const m3DistanceProxy* proxy)
{
    float farthest = 0.0f;
    for (int32_t i = 0; i < proxy->count; ++i)
    {
        farthest = m3MaxF(farthest, m3Length3(proxy->points[i]));
    }
    return farthest;
}

// Whether every product of the search by distance stays finite. An infinite
// one can pass there for an overlap. Its simplex has edges up to twice the two
// shapes' sizes and corners as far off as they lie apart, and its largest
// products are the squares of an edge's length to the fourth times a corner's
// distance (a triangle's height, over its area) and a corner's distance cubed
// (the volumes a tetrahedron forms with the origin).
M3_NODISCARD static bool DistanceInRange(const m3TOIInput* input)
{
    float size = Farthest(&input->proxyA) + Farthest(&input->proxyB);
    float away = size + m3Length3(m3Sub3(input->sweepB.c1, input->sweepA.c1)) +
                 m3Length3(m3Sub3(input->sweepB.c2, input->sweepB.c1));
    float edge = 16.0f * m3MaxF(size * size, 1.0f);
    float span = 16.0f * away * away;
    return m3FiniteF(edge * edge * span) && m3FiniteF(4.0f * span * away);
}

// Against a face hundreds of times the cast's size the ray cast can circle in
// its rounding and end without an answer. The slower search by distance then
// has one, but for sizes out of its range, which miss as they did.
static m3TOIOutput SearchAgain(const m3TOIInput* input, m3TOIOutput failed)
{
    return DistanceInRange(input) ? m3TimeOfImpact(input) : failed;
}

// When the cast meets one convex shape.
static m3TOIOutput PieceTime(const m3TOIInput* input, bool box)
{
    m3TOIOutput out = m3CastTimeOfImpact(input, box);
    return out.state == m3_toiStateFailed ? SearchAgain(input, out) : out;
}

// A cast against a static surface's pieces: its triangles, or a voxel
// chunk's boxes. The sweeps of the surface and of the cast are relative
// to the cast's start, and the cast's path is kept in the surface's frame
// with the cast shape's reach, so only pieces near the path are gathered
// and a piece is tried only while it lies within the path up to the
// earliest hit found so far.
typedef struct SurfaceCast
{
    m3ShapeCastContext* ctx;
    int32_t shape;
    Piece piece;                 // the one being tried
    const m3HeightFieldData* hf; // a height field target, for its cells' paint
    int32_t cell;                // the height field cell being tried
    m3Sweep surface;
    m3Sweep cast;
    // The cast's base from fraction 0 to 1 in the surface's frame, its
    // reach the cast shape's farthest point from the base with skin, and
    // until the earliest hit so far.
    m3SurfacePath path;
    m3Vec3 pathLo; // the box of that path up to the earliest hit
    m3Vec3 pathHi;
    m3PathCast along; // what every piece's cast has in common
} SurfaceCast;

// The box the cast covers in the surface's frame up to the earliest hit.
static void KeepPathBox(SurfaceCast* sc)
{
    m3Vec3 start = sc->path.start;
    m3Vec3 end = m3Add3(start, m3MulSV3(sc->path.until, m3Sub3(sc->path.end, start)));
    float r = sc->path.reach;
    sc->pathLo = (m3Vec3){m3MinF(start.x, end.x) - r, m3MinF(start.y, end.y) - r,
                          m3MinF(start.z, end.z) - r};
    sc->pathHi = (m3Vec3){m3MaxF(start.x, end.x) + r, m3MaxF(start.y, end.y) + r,
                          m3MaxF(start.z, end.z) + r};
}

static void SurfaceCastBegin(m3ShapeCastContext* ctx, int32_t shape, SurfaceCast* sc)
{
    m3Transform xf = m3ShapeWorldTransform(ctx->world, shape);
    sc->ctx = ctx;
    sc->shape = shape;
    sc->piece = s_noPiece;
    sc->hf = NULL;
    sc->cell = 0;
    sc->surface.localCenter = (m3Vec3){0.0f, 0.0f, 0.0f};
    sc->surface.c1 = (m3Vec3){(float)(xf.p.x - ctx->base.x), (float)(xf.p.y - ctx->base.y),
                              (float)(xf.p.z - ctx->base.z)};
    sc->surface.c2 = sc->surface.c1;
    sc->surface.q1 = xf.q;
    sc->surface.q2 = xf.q;
    sc->cast.localCenter = (m3Vec3){0.0f, 0.0f, 0.0f};
    sc->cast.c1 = (m3Vec3){0.0f, 0.0f, 0.0f};
    sc->cast.c2 = ctx->translation;
    sc->cast.q1 = m3MakeIdentityQuat();
    sc->cast.q2 = m3MakeIdentityQuat();
    sc->path.start = m3InvRotateVec3(xf.q, m3Neg3(sc->surface.c1));
    sc->path.end = m3InvRotateVec3(xf.q, m3Sub3(ctx->translation, sc->surface.c1));
    float farthest = 0.0f;
    for (int32_t k = 0; k < ctx->castPointCount; ++k)
    {
        farthest = m3MaxF(farthest, m3Length3(ctx->castPoints[k]));
    }
    sc->path.reach = farthest + ctx->castRadius + M3_AABB_MARGIN;
    sc->path.until = ctx->best.hit ? ctx->best.fraction : 1.0f;
    KeepPathBox(sc);
    m3DistanceProxy moved = {ctx->castPoints, ctx->castPointCount, ctx->castRadius};
    m3BeginPathCast(&sc->along, &sc->surface, &sc->cast, &moved);
}

// One piece's time of impact, kept when it is the earliest hit, ties to
// the lower shape index. A piece outside the cast's path up to the
// earliest hit so far cannot come earlier and is not tried.
static void CastPiece(SurfaceCast* sc, const m3Vec3* points, int32_t count, m3Vec3 lo, m3Vec3 hi)
{
    m3ShapeCastContext* ctx = sc->ctx;
    int32_t shape = sc->shape;
    if (hi.x < sc->pathLo.x || lo.x > sc->pathHi.x || hi.y < sc->pathLo.y || lo.y > sc->pathHi.y ||
        hi.z < sc->pathLo.z || lo.z > sc->pathHi.z)
    {
        return;
    }
    const m3DistanceProxy piece = {points, count, 0.0f};
    m3TOIOutput out = m3CastAlong(&sc->along, &piece, m3ProxyIsBox(&piece), sc->path.until);
    if (out.state == m3_toiStateFailed)
    {
        const m3TOIInput input = {piece, sc->along.in.proxyB, sc->surface, sc->cast,
                                  sc->path.until};
        out = SearchAgain(&input, out);
    }
    if (out.state == m3_toiStateHit &&
        (!ctx->best.hit || out.fraction < ctx->best.fraction ||
         (out.fraction == ctx->best.fraction && shape < ctx->bestShape)))
    {
        KeepHit(ctx, shape, out.fraction, out.normal, sc->piece);
    }
    else if (out.state == m3_toiStateOverlapped &&
             (!ctx->best.hit || 0.0f < ctx->best.fraction ||
              (0.0f == ctx->best.fraction && shape < ctx->bestShape)))
    {
        KeepHit(ctx, shape, 0.0f, (m3Vec3){0.0f, 0.0f, 0.0f}, sc->piece);
    }
    else
    {
        return;
    }
    sc->path.until = ctx->best.fraction;
    KeepPathBox(sc);
}

M3_NODISCARD static bool CastTriangle(const m3Vec3 tri[3], void* context)
{
    m3Vec3 tv[3] = {tri[0], tri[1], tri[2]};
    m3Vec3 lo = {m3MinF(tv[0].x, m3MinF(tv[1].x, tv[2].x)),
                 m3MinF(tv[0].y, m3MinF(tv[1].y, tv[2].y)),
                 m3MinF(tv[0].z, m3MinF(tv[1].z, tv[2].z))};
    m3Vec3 hi = {m3MaxF(tv[0].x, m3MaxF(tv[1].x, tv[2].x)),
                 m3MaxF(tv[0].y, m3MaxF(tv[1].y, tv[2].y)),
                 m3MaxF(tv[0].z, m3MaxF(tv[1].z, tv[2].z))};
    CastPiece((SurfaceCast*)context, tv, 3, lo, hi);
    return true;
}

// Mesh targets: per-triangle TOI over the triangles in the cast's path
// (the same recipe as continuous collision).
static void CastMesh(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
    SurfaceCast sc;
    SurfaceCastBegin(ctx, shape, &sc);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]], &sc.path,
                        &gather);
    for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
    {
        m3Vec3 tv[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                        mesh->vertices[mesh->indices[3 * t + 1]],
                        mesh->vertices[mesh->indices[3 * t + 2]]};
        sc.piece = (Piece){mesh->triMaterials[t], t};
        (void)CastTriangle(tv, &sc);
    }
}

// A height field cell's triangle, wearing its cell's material group.
M3_NODISCARD static bool CastCellTriangle(const m3Vec3 tri[3], void* context)
{
    SurfaceCast* sc = (SurfaceCast*)context;
    sc->piece.material = sc->hf->materialCount > 0 ? sc->hf->cellMaterials[sc->cell] : 0;
    sc->piece.element = sc->cell;
    return CastTriangle(tri, context);
}

// Height field grid targets: the same recipe over the triangles of the
// cells near the cast's path.
static void CastHeightField(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    SurfaceCast sc;
    SurfaceCastBegin(ctx, shape, &sc);
    sc.hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
    sc.cell = 0;
    m3HeightFieldVisitPath(sc.hf, &sc.path, CastCellTriangle, &sc, &sc.cell);
}

// Voxel targets: per-box TOI against the merged surface, unextended
// (queries report true geometry; the seam extension is a contact-only
// device).
static void CastVoxels(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = world->voxels.voxelData[slot].cellSize;
    SurfaceCast sc;
    SurfaceCastBegin(ctx, shape, &sc);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&surface->bvh, &sc.path, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 lo;
        m3Vec3 hi;
        m3VoxelBoxBounds(surface, cell, g, &lo, &hi);
        m3Vec3 corners[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            corners[k] = (m3Vec3){(k & 1) != 0 ? hi.x : lo.x, (k & 2) != 0 ? hi.y : lo.y,
                                  (k & 4) != 0 ? hi.z : lo.z};
        }
        CastPiece(&sc, corners, 8, lo, hi);
    }
}

// Whether the cast's reach misses a box shape before maxFraction: its
// path, in the shape's frame where the box is centered, against the box
// grown by the reach. The tree sweep tests the leaf's box the same way;
// the shape's own box, turned with its body, is tighter. Its time of
// impact could then only be a miss, since it stops at most a slop short
// of the box, and a fraction at maxFraction is still tested. The box
// grows by a hundred-thousandth of the sizes in play too: the turn into
// the shape's frame, the growth and the time of impact itself each round
// in proportion to them, a millimetre at 10 km, and the reach's own
// margin is a few millimetres.
M3_NODISCARD static bool BoxOutOfReach(const m3ShapeCastContext* ctx, m3Vec3 half,
                                       const m3Transform* xf, float maxFraction)
{
    m3Vec3 rel = {(float)(ctx->base.x - xf->p.x), (float)(ctx->base.y - xf->p.y),
                  (float)(ctx->base.z - xf->p.z)};
    m3Vec3 o = m3InvRotateVec3(xf->q, rel);
    m3Vec3 d = m3InvRotateVec3(xf->q, ctx->translation);
    const float origin[3] = {o.x, o.y, o.z};
    const float path[3] = {d.x, d.y, d.z};
    float size = m3MaxF(m3MaxF(half.x, half.y), half.z) +
                 m3MaxF(m3MaxF(m3AbsF(o.x), m3AbsF(o.y)), m3AbsF(o.z)) + m3AbsF(d.x) + m3AbsF(d.y) +
                 m3AbsF(d.z);
    float grow = ctx->reach + 1.0e-5f * size;
    const float extent[3] = {half.x + grow, half.y + grow, half.z + grow};
    float enter = 0.0f;
    float leave = maxFraction;
    for (int32_t k = 0; k < 3; ++k)
    {
        if (path[k] == 0.0f)
        {
            if (origin[k] < -extent[k] || origin[k] > extent[k])
            {
                return true;
            }
            continue;
        }
        float inverse = 1.0f / path[k];
        float t1 = (-extent[k] - origin[k]) * inverse;
        float t2 = (extent[k] - origin[k]) * inverse;
        enter = m3MaxF(enter, m3MinF(t1, t2));
        leave = m3MinF(leave, m3MaxF(t1, t2));
        if (enter > leave)
        {
            return true;
        }
    }
    return false;
}

// A convex target: one TOI against the shape's proxy at rest.
static void CastConvexTarget(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    int32_t body = world->shapes.shapeBody[shape];
    m3Vec3 scratch[2];
    m3TOIInput input;
    input.proxyA = m3MakeShapeProxy(world, shape, scratch);
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    float maxFraction = ctx->best.hit ? ctx->best.fraction : 1.0f;
    bool box = m3ProxyIsBox(&input.proxyA);
    if (box && BoxOutOfReach(ctx, input.proxyA.points[6], &xf, maxFraction))
    {
        return; // its time of impact could only be a miss
    }
    input.proxyB.points = ctx->castPoints;
    input.proxyB.count = ctx->castPointCount;
    input.proxyB.radius = ctx->castRadius;

    // The target stands still, so any center gives the same sweep: the
    // body's where the shape has the body's frame, else the shape's origin.
    m3Vec3 center = world->shapes.shapeHasOffset[shape] == 0 ? world->bodies.localCenters[body]
                                                             : (m3Vec3){0.0f, 0.0f, 0.0f};
    m3Vec3 rlc = m3RotateVec3(xf.q, center);
    input.sweepA.localCenter = center;
    input.sweepA.c1 = (m3Vec3){(float)(xf.p.x + (double)rlc.x - ctx->base.x),
                               (float)(xf.p.y + (double)rlc.y - ctx->base.y),
                               (float)(xf.p.z + (double)rlc.z - ctx->base.z)};
    input.sweepA.c2 = input.sweepA.c1;
    input.sweepA.q1 = xf.q;
    input.sweepA.q2 = xf.q;

    input.sweepB.localCenter = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.sweepB.c1 = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.sweepB.c2 = ctx->translation;
    input.sweepB.q1 = m3MakeIdentityQuat();
    input.sweepB.q2 = m3MakeIdentityQuat();
    input.maxFraction = maxFraction;

    m3TOIOutput out = PieceTime(&input, box);
    if (out.state == m3_toiStateHit &&
        (!ctx->best.hit || out.fraction < ctx->best.fraction ||
         (out.fraction == ctx->best.fraction && shape < ctx->bestShape)))
    {
        KeepHit(ctx, shape, out.fraction, out.normal, s_noPiece);
    }
    else if (out.state == m3_toiStateOverlapped)
    {
        if (!ctx->best.hit || 0.0f < ctx->best.fraction ||
            (0.0f == ctx->best.fraction && shape < ctx->bestShape))
        {
            KeepHit(ctx, shape, 0.0f, (m3Vec3){0.0f, 0.0f, 0.0f},
                    s_noPiece); // the start-overlapped contract
        }
    }
}

static void ShapeCastTestShape(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    int32_t body = world->shapes.shapeBody[shape];
    if (body == ctx->ignoreBody)
    {
        return; // the caster's own body never blocks its cast
    }
    if (ctx->pastSensors && world->shapes.shapeSensor[shape] != 0)
    {
        return;
    }
    if (world->bodies.bodyEnabled[body] == 0)
    {
        return; // disabled bodies vanish from queries
    }
    if (!m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                      ctx->world->shapes.shapeCategory[shape], ctx->world->shapes.shapeMask[shape]))
    {
        return; // filtered out
    }
    if (world->shapes.shapeType[shape] == (uint8_t)m3_voxelChunkShape)
    {
        CastVoxels(ctx, shape);
        return;
    }
    if (world->shapes.shapeType[shape] == (uint8_t)m3_meshShape)
    {
        CastMesh(ctx, shape);
        return;
    }
    if (world->shapes.shapeType[shape] == (uint8_t)m3_heightFieldShape)
    {
        CastHeightField(ctx, shape);
        return;
    }
    CastConvexTarget(ctx, shape);
}

// A plane target for a convex cast: conservative advance along the
// analytic support distance (the CCD plane recipe).
static void ShapeCastTestPlane(m3ShapeCastContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    if (world->shapes.shapeBody[shape] == ctx->ignoreBody ||
        (ctx->pastSensors && world->shapes.shapeSensor[shape] != 0))
    {
        return;
    }
    if (world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] == 0)
    {
        return; // disabled bodies vanish from queries
    }
    if (!m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                      world->shapes.shapeCategory[shape], world->shapes.shapeMask[shape]))
    {
        return; // filtered out
    }
    double planeOffset;
    m3Vec3 n = m3PlaneWorld(world, shape, &planeOffset);
    float offset =
        (float)planeOffset -
        (float)((double)n.x * ctx->base.x + (double)n.y * ctx->base.y + (double)n.z * ctx->base.z);
    const float linearSlop = 0.005f;
    // sep below is measured to the cast shape's SKIN (the radius is
    // already subtracted), so the stop target is one slop, full
    // stop. A target of castRadius - slop would count the radius
    // twice and park every cast one radius short of the plane.
    float target = linearSlop;
    float tolerance = 0.25f * linearSlop;
    float rate = -m3Dot3(n, ctx->translation);
    if (!(rate > 0.0f))
    {
        return; // moving away or parallel
    }
    float t = 0.0f;
    float maxFraction = ctx->best.hit ? ctx->best.fraction : 1.0f;
    for (int32_t iter = 0; iter < 25; ++iter)
    {
        // Support of the cast proxy toward the plane at time t.
        float minD = 3.4e38f;
        for (int32_t k = 0; k < ctx->castPointCount; ++k)
        {
            m3Vec3 p = m3Add3(ctx->castPoints[k], m3MulSV3(t, ctx->translation));
            minD = m3MinF(minD, m3Dot3(n, p));
        }
        float sep = minD - offset - ctx->castRadius;
        if (sep <= 0.0f && t == 0.0f)
        {
            // Start overlapped.
            if (!ctx->best.hit || 0.0f < ctx->best.fraction ||
                (0.0f == ctx->best.fraction && shape < ctx->bestShape))
            {
                KeepHit(ctx, shape, 0.0f, (m3Vec3){0.0f, 0.0f, 0.0f}, s_noPiece);
            }
            return;
        }
        // A step goes to where the target is left, so one that lands lower, or
        // that no longer moves t, is there but for a float's rounding, which
        // from tens of kilometers away is more than the target.
        float next = t + (sep - target) / rate;
        if (sep <= target + tolerance || next == t)
        {
            if (t < maxFraction || (t == maxFraction && (!ctx->best.hit || shape < ctx->bestShape)))
            {
                KeepHit(ctx, shape, t, n, s_noPiece);
            }
            return;
        }
        t = next;
        if (t > maxFraction)
        {
            return;
        }
    }
}

static void TestAnyShape(m3ShapeCastContext* ctx, int32_t shape)
{
    if (ctx->best.hit && ctx->best.fraction == 0.0f && shape > ctx->bestShape)
    {
        return; // nothing comes before the start, and the lower shape wins there
    }
    if (ctx->world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        ShapeCastTestPlane(ctx, shape);
        return;
    }
    ShapeCastTestShape(ctx, shape);
}

static float ShapeCastCallback(int32_t shape, void* userContext)
{
    m3ShapeCastContext* ctx = (m3ShapeCastContext*)userContext;
    TestAnyShape(ctx, shape);
    return ctx->best.hit ? ctx->best.fraction : 1.0f;
}

// Fills a cast that sees every body and sensor the filter lets it. False, and
// nothing to cast, for an argument no cast takes.
M3_NODISCARD static bool PrepareCast(m3ShapeCastContext* ctx, const m3World* world, m3Pos3 base,
                                     const m3Vec3* points, int32_t pointCount, float radius,
                                     m3Vec3 translation, m3QueryFilter filter)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->ignoreBody = -1;
    ctx->filter = filter;
    ctx->best.fraction = 1.0f;
    ctx->bestShape = INT32_MAX;
    // A skinless cast (radius zero) is legal for real point clouds:
    // boxes and hulls cast their corners; spheres and capsules keep
    // their mandatory skin.
    bool valid = world != NULL && points != NULL && pointCount >= 1 &&
                 pointCount <= M3_MAX_CAST_POINTS && m3FiniteF(radius) && radius >= 0.0f &&
                 (radius > 0.0f || pointCount >= 2) && m3FinitePos3(base) &&
                 translation.x >= -M3_CAST_LIMIT && translation.x <= M3_CAST_LIMIT &&
                 translation.y >= -M3_CAST_LIMIT && translation.y <= M3_CAST_LIMIT &&
                 translation.z >= -M3_CAST_LIMIT && translation.z <= M3_CAST_LIMIT;
    for (int32_t k = 0; valid && k < pointCount; ++k)
    {
        valid = m3FiniteV3(points[k]);
        ctx->castPoints[k] = points[k];
    }
    if (!valid)
    {
        return false;
    }
    ctx->world = world;
    ctx->base = base;
    ctx->castPointCount = pointCount;
    ctx->castRadius = radius;
    ctx->translation = translation;
    return true;
}

// Tests the leaves the cast's reach sweeps into, nearest first, each callback
// cutting the sweep at what it returns, then every plane. The reach is the
// cast's extent and m3SweepPad's margin, so a skipped leaf could only have
// been hit later than the cut.
static void SweepShapes(m3ShapeCastContext* ctx, float (*callback)(int32_t, void*), void* user)
{
    const m3World* world = ctx->world;
    float extent = ctx->castRadius;
    for (int32_t k = 0; k < ctx->castPointCount; ++k)
    {
        m3Vec3 p = ctx->castPoints[k];
        extent = m3MaxF(extent, sqrtf(m3Dot3(p, p)) + ctx->castRadius);
    }
    double origin[3] = {ctx->base.x, ctx->base.y, ctx->base.z};
    double delta[3] = {(double)ctx->translation.x, (double)ctx->translation.y,
                       (double)ctx->translation.z};
    double pad = m3SweepPad(delta, (double)extent);
    ctx->reach = (float)pad;
    m3TreeSweep(&world->broadphase.tree, origin, delta, pad, 1.0f, callback, user);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        (void)callback(world->shapes.planeShapes[k], user);
    }
}

// The cast's origin where it met its best hit.
static void PlaceHit(m3ShapeCastContext* ctx)
{
    float t = ctx->best.fraction;
    ctx->best.point.x = ctx->base.x + (double)(t * ctx->translation.x);
    ctx->best.point.y = ctx->base.y + (double)(t * ctx->translation.y);
    ctx->best.point.z = ctx->base.z + (double)(t * ctx->translation.z);
}

static m3CastResult ClosestOf(m3ShapeCastContext* ctx)
{
    SweepShapes(ctx, ShapeCastCallback, ctx);
    if (ctx->best.hit)
    {
        PlaceHit(ctx);
    }
    return ctx->best;
}

static m3CastResult CastConvexFiltered(const m3World* world, m3Pos3 base, const m3Vec3* points,
                                       int32_t pointCount, float radius, m3Vec3 translation,
                                       m3QueryFilter filter)
{
    m3ShapeCastContext ctx;
    if (!PrepareCast(&ctx, world, base, points, pointCount, radius, translation, filter))
    {
        m3Refuse(world, m3_errorInvalid);
        return ctx.best;
    }
    return ClosestOf(&ctx);
}

typedef struct CastAllContext
{
    m3ShapeCastContext cast;
    m3HitList list;
} CastAllContext;

// One shape's earliest hit, whatever the others gave.
static float CastAllCallback(int32_t shape, void* userContext)
{
    CastAllContext* ctx = (CastAllContext*)userContext;
    memset(&ctx->cast.best, 0, sizeof(ctx->cast.best));
    ctx->cast.best.fraction = 1.0f;
    ctx->cast.bestShape = INT32_MAX;
    TestAnyShape(&ctx->cast, shape);
    if (ctx->cast.best.hit)
    {
        PlaceHit(&ctx->cast);
        m3HitListAdd(&ctx->list, &ctx->cast.best);
    }
    return 1.0f; // the sweep goes on to its end
}

static int32_t CastConvexAll(const m3World* world, m3Pos3 base, const m3Vec3* points,
                             int32_t pointCount, float radius, m3Vec3 translation,
                             m3QueryFilter filter, m3CastHit* hitsOut, int32_t capacity)
{
    CastAllContext ctx;
    if (!m3ListOutputValid(hitsOut, capacity) ||
        !PrepareCast(&ctx.cast, world, base, points, pointCount, radius, translation, filter))
    {
        return m3RefuseList(world, hitsOut, capacity, sizeof(*hitsOut));
    }
    ctx.list = (m3HitList){hitsOut, capacity, 0, 0};
    SweepShapes(&ctx.cast, CastAllCallback, &ctx);
    return ctx.list.total;
}

// The corners of a box relative to its center. False for a box no cast takes.
M3_NODISCARD static bool BoxCorners(m3Vec3 halfExtents, m3Quat rotation, m3Vec3 corners[8])
{
    float qq = rotation.x * rotation.x + rotation.y * rotation.y + rotation.z * rotation.z +
               rotation.w * rotation.w;
    if (!m3FiniteV3(halfExtents) || !m3FiniteQuat(rotation) || !(halfExtents.x > 0.0f) ||
        !(halfExtents.y > 0.0f) || !(halfExtents.z > 0.0f) || !(qq > 0.98f) || !(qq < 1.02f))
    {
        return false;
    }
    m3Quat turn = m3UnitQuat(rotation);
    for (int32_t c = 0; c < 8; ++c)
    {
        m3Vec3 local = {(c & 1) != 0 ? halfExtents.x : -halfExtents.x,
                        (c & 2) != 0 ? halfExtents.y : -halfExtents.y,
                        (c & 4) != 0 ? halfExtents.z : -halfExtents.z};
        corners[c] = m3RotateVec3(turn, local);
    }
    return true;
}

M3_NODISCARD static M3_NOINLINE bool
WorldCastBoxClosestWorker(const m3World* world, m3Pos3 center, m3Vec3 halfExtents, m3Quat rotation,
                          m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    m3Vec3 corners[8];
    if (!m3FinitePos3(center) || !m3FiniteV3(translation) ||
        !BoxCorners(halfExtents, rotation, corners))
    {
        m3Refuse(world, m3_errorInvalid);
        return false; // hostile input: the cast quietly misses, loudly
                      // documented (the query contract has no id to
                      // refuse with)
    }
    if (world == NULL)
    {
        return false;
    }
    return m3TakeCastHit(CastConvexFiltered(world, center, corners, 8, 0.0f, translation, filter),
                         hitOut);
}

bool m3World_CastBoxClosest(const m3World* world, m3Pos3 center, m3Vec3 halfExtents,
                            m3Quat rotation, m3Vec3 translation, m3QueryFilter filter,
                            m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result = WorldCastBoxClosestWorker(world, center, halfExtents, rotation, translation,
                                            filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

M3_NODISCARD static M3_NOINLINE bool
WorldCastHullClosestWorker(const m3World* world, m3Pos3 base, const m3Vec3* points, int32_t count,
                           m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    if (points == NULL || count < 2 || count > M3_MAX_CAST_POINTS || !m3FinitePos3(base) ||
        !m3FiniteV3(translation))
    {
        m3Refuse(world, m3_errorInvalid);
        return false; // a one-point skinless cast is a ray: use rays
    }
    for (int32_t k = 0; k < count; ++k)
    {
        if (!m3FiniteV3(points[k]))
        {
            m3Refuse(world, m3_errorInvalid);
            return false;
        }
    }
    if (world == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    return m3TakeCastHit(CastConvexFiltered(world, base, points, count, 0.0f, translation, filter),
                         hitOut);
}

bool m3World_CastHullClosest(const m3World* world, m3Pos3 base, const m3Vec3* points, int32_t count,
                             m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result =
        WorldCastHullClosestWorker(world, base, points, count, translation, filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

m3CastResult m3CastConvexClosestEx(const m3World* worldPtr, m3Pos3 base, const m3Vec3* points,
                                   int32_t pointCount, float radius, m3Vec3 translation,
                                   int32_t ignoreBody, const m3QueryFilter* filter)
{
    m3ShapeCastContext ctx;
    if (!PrepareCast(&ctx, worldPtr, base, points, pointCount, radius, translation,
                     filter != NULL ? *filter : m3DefaultQueryFilter()))
    {
        m3Refuse(worldPtr, m3_errorInvalid);
        return ctx.best;
    }
    ctx.ignoreBody = ignoreBody;
    ctx.pastSensors = true; // sensors do not stop a mover
    return ClosestOf(&ctx);
}

M3_NODISCARD static M3_NOINLINE bool
WorldCastSphereClosestWorker(const m3World* world, m3Pos3 center, float radius, m3Vec3 translation,
                             m3QueryFilter filter, m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    m3Vec3 point = {0.0f, 0.0f, 0.0f};
    return m3TakeCastHit(CastConvexFiltered(world, center, &point, 1, radius, translation, filter),
                         hitOut);
}

bool m3World_CastSphereClosest(const m3World* world, m3Pos3 center, float radius,
                               m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result = WorldCastSphereClosestWorker(world, center, radius, translation, filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

M3_NODISCARD static M3_NOINLINE bool
WorldCastCapsuleClosestWorker(const m3World* world, m3Pos3 center, m3Vec3 point1, m3Vec3 point2,
                              float radius, m3Vec3 translation, m3QueryFilter filter,
                              m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    m3Vec3 points[2] = {point1, point2};
    return m3TakeCastHit(CastConvexFiltered(world, center, points, 2, radius, translation, filter),
                         hitOut);
}

bool m3World_CastCapsuleClosest(const m3World* world, m3Pos3 center, m3Vec3 point1, m3Vec3 point2,
                                float radius, m3Vec3 translation, m3QueryFilter filter,
                                m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result = WorldCastCapsuleClosestWorker(world, center, point1, point2, radius, translation,
                                                filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

// ------------------------------------------------------------------
// Every hit of a sweep, by the ray's rules (src/query.c).
// ------------------------------------------------------------------

static M3_NOINLINE int32_t WorldCastSphereAllWorker(const m3World* world, m3Pos3 center,
                                                    float radius, m3Vec3 translation,
                                                    m3QueryFilter filter, m3CastHit* hitsOut,
                                                    int32_t capacity)
{
    m3Vec3 point = {0.0f, 0.0f, 0.0f};
    return CastConvexAll(world, center, &point, 1, radius, translation, filter, hitsOut, capacity);
}

int32_t m3World_CastSphereAll(const m3World* world, m3Pos3 center, float radius, m3Vec3 translation,
                              m3QueryFilter filter, m3CastHit* hitsOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result =
        WorldCastSphereAllWorker(world, center, radius, translation, filter, hitsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t WorldCastCapsuleAllWorker(const m3World* world, m3Pos3 center,
                                                     m3Vec3 point1, m3Vec3 point2, float radius,
                                                     m3Vec3 translation, m3QueryFilter filter,
                                                     m3CastHit* hitsOut, int32_t capacity)
{
    m3Vec3 points[2] = {point1, point2};
    return CastConvexAll(world, center, points, 2, radius, translation, filter, hitsOut, capacity);
}

int32_t m3World_CastCapsuleAll(const m3World* world, m3Pos3 center, m3Vec3 point1, m3Vec3 point2,
                               float radius, m3Vec3 translation, m3QueryFilter filter,
                               m3CastHit* hitsOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldCastCapsuleAllWorker(world, center, point1, point2, radius, translation,
                                               filter, hitsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t WorldCastBoxAllWorker(const m3World* world, m3Pos3 center,
                                                 m3Vec3 halfExtents, m3Quat rotation,
                                                 m3Vec3 translation, m3QueryFilter filter,
                                                 m3CastHit* hitsOut, int32_t capacity)
{
    m3Vec3 corners[8];
    bool box = BoxCorners(halfExtents, rotation, corners);
    return CastConvexAll(world, center, box ? corners : NULL, 8, 0.0f, translation, filter, hitsOut,
                         capacity);
}

int32_t m3World_CastBoxAll(const m3World* world, m3Pos3 center, m3Vec3 halfExtents, m3Quat rotation,
                           m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitsOut,
                           int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldCastBoxAllWorker(world, center, halfExtents, rotation, translation,
                                           filter, hitsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t WorldCastHullAllWorker(const m3World* world, m3Pos3 base,
                                                  const m3Vec3* points, int32_t count,
                                                  m3Vec3 translation, m3QueryFilter filter,
                                                  m3CastHit* hitsOut, int32_t capacity)
{
    // One point without a skin is a ray, which the radius of zero refuses.
    return CastConvexAll(world, base, points, count, 0.0f, translation, filter, hitsOut, capacity);
}

int32_t m3World_CastHullAll(const m3World* world, m3Pos3 base, const m3Vec3* points, int32_t count,
                            m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitsOut,
                            int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result =
        WorldCastHullAllWorker(world, base, points, count, translation, filter, hitsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}
