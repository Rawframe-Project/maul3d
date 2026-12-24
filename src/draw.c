// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Debug draw: wireframe everything through two primitives.
// Read-only by construction: every function takes the world state as
// it stands and emits segments; the twin-hash test holds the
// no-mutation promise on every commit.

#include "maul3d/draw.h"

#include "broad_phase.h"
#include "fpenv.h"
#include "further.h"
#include "manifold.h"
#include "misuse.h"
#include "shape_state.h"
#include "world_internal.h"

#include <stddef.h>

#define M3_DRAW_COLOR_AWAKE     0x4FA3FFu
#define M3_DRAW_COLOR_SLEEP     0x777788u
#define M3_DRAW_COLOR_STATIC    0x66BB66u
#define M3_DRAW_COLOR_KINEMATIC 0xC9A227u
#define M3_DRAW_COLOR_SENSOR    0xAA66CCu
#define M3_DRAW_COLOR_CONTACT   0xFF5544u
#define M3_DRAW_COLOR_JOINT     0xFFFFFFu
#define M3_DRAW_COLOR_AABB      0x333344u

#define M3_DRAW_CIRCLE_SEGMENTS 16

typedef struct m3DrawContext
{
    const m3DebugDraw* draw;
    const m3World* world;
} m3DrawContext;

// The callbacks are host code: they run in the host's floating-point
// environment, each through a helper whose body is only that call.
static M3_NOINLINE void HostSegment(const m3DebugDraw* draw, m3Pos3 p1, m3Pos3 p2, uint32_t color)
{
    m3FloatHost host = m3FloatHostEnter();
    draw->drawSegment(p1, p2, color, draw->context);
    m3FloatHostLeave(host);
}

static M3_NOINLINE void HostPoint(const m3DebugDraw* draw, m3Pos3 p, float size, uint32_t color)
{
    m3FloatHost host = m3FloatHostEnter();
    draw->drawPoint(p, size, color, draw->context);
    m3FloatHostLeave(host);
}

static M3_NOINLINE void HostTriangle(const m3DebugDraw* draw, m3Pos3 a, m3Pos3 b, m3Pos3 c,
                                     uint32_t color)
{
    m3FloatHost host = m3FloatHostEnter();
    draw->drawTriangle(a, b, c, color, draw->context);
    m3FloatHostLeave(host);
}

static m3Pos3 ToWorld(const m3Transform* xf, m3Vec3 local)
{
    m3Vec3 r = m3RotateVec3(xf->q, local);
    return (m3Pos3){xf->p.x + (double)r.x, xf->p.y + (double)r.y, xf->p.z + (double)r.z};
}

static void Segment(const m3DrawContext* ctx, m3Pos3 p1, m3Pos3 p2, uint32_t color)
{
    if (ctx->draw->drawSegment != NULL)
    {
        HostSegment(ctx->draw, p1, p2, color);
    }
}

static void Point(const m3DrawContext* ctx, m3Pos3 p, float size, uint32_t color)
{
    if (ctx->draw->drawPoint != NULL)
    {
        HostPoint(ctx->draw, p, size, color);
    }
}

// A circle of fixed segment count around `center`, in the plane
// spanned by two body-frame axes, transformed out.
static void Circle(const m3DrawContext* ctx, const m3Transform* xf, m3Vec3 center, m3Vec3 axis1,
                   m3Vec3 axis2, float radius, uint32_t color)
{
    m3Vec3 previous = m3Add3(center, m3MulSV3(radius, axis1));
    for (int32_t k = 1; k <= M3_DRAW_CIRCLE_SEGMENTS; ++k)
    {
        float angle = (float)k * (2.0f * M3_PI / (float)M3_DRAW_CIRCLE_SEGMENTS);
        m3CosSin cs = m3ComputeCosSin(angle);
        m3Vec3 next =
            m3Add3(center, m3Add3(m3MulSV3(radius * cs.c, axis1), m3MulSV3(radius * cs.s, axis2)));
        Segment(ctx, ToWorld(xf, previous), ToWorld(xf, next), color);
        previous = next;
    }
}

static uint32_t ShapeColor(const m3World* world, int32_t shape, const m3DebugDraw* draw)
{
    if (world->shapes.shapeSensor[shape] != 0)
    {
        return M3_DRAW_COLOR_SENSOR;
    }
    int32_t body = world->shapes.shapeBody[shape];
    uint8_t type = world->bodies.types[body];
    if (type == (uint8_t)m3_staticBody)
    {
        return M3_DRAW_COLOR_STATIC;
    }
    if (type == (uint8_t)m3_kinematicBody)
    {
        return M3_DRAW_COLOR_KINEMATIC;
    }
    if (draw->drawSleepTint && world->bodies.awake[body] == 0)
    {
        return M3_DRAW_COLOR_SLEEP;
    }
    return M3_DRAW_COLOR_AWAKE;
}

// The twelve edges of a box whose corner k has bit 0 for x, 1 for y and
// 2 for z set when it sits on the upper bound.
static const int32_t s_boxEdges[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                          {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

static void DrawSphere(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape,
                       uint32_t color)
{
    m3Vec3 c = ctx->world->shapes.shapeGeom[shape].v;
    float r = ctx->world->shapes.shapeGeom[shape].s;
    Circle(ctx, xf, c, (m3Vec3){1.0f, 0.0f, 0.0f}, (m3Vec3){0.0f, 1.0f, 0.0f}, r, color);
    Circle(ctx, xf, c, (m3Vec3){0.0f, 1.0f, 0.0f}, (m3Vec3){0.0f, 0.0f, 1.0f}, r, color);
    Circle(ctx, xf, c, (m3Vec3){0.0f, 0.0f, 1.0f}, (m3Vec3){1.0f, 0.0f, 0.0f}, r, color);
}

// Two end rings and four side rails.
static void DrawCapsule(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape,
                        uint32_t color)
{
    m3Vec3 p1 = ctx->world->shapes.shapeGeom[shape].v;
    m3Vec3 p2 = ctx->world->shapes.shapeGeom[shape].v2;
    float r = ctx->world->shapes.shapeGeom[shape].s;
    m3Vec3 t1;
    m3Vec3 t2;
    m3MakeTangentBasis(m3Normalize3(m3Sub3(p2, p1)), &t1, &t2);
    Circle(ctx, xf, p1, t1, t2, r, color);
    Circle(ctx, xf, p2, t1, t2, r, color);
    m3Vec3 dirs[4] = {t1, m3Neg3(t1), t2, m3Neg3(t2)};
    for (int32_t k = 0; k < 4; ++k)
    {
        m3Vec3 offset = m3MulSV3(r, dirs[k]);
        Segment(ctx, ToWorld(xf, m3Add3(p1, offset)), ToWorld(xf, m3Add3(p2, offset)), color);
    }
}

static void Triangle(const m3DrawContext* ctx, const m3Transform* xf, m3Vec3 a, m3Vec3 b, m3Vec3 c,
                     uint32_t color)
{
    Segment(ctx, ToWorld(xf, a), ToWorld(xf, b), color);
    Segment(ctx, ToWorld(xf, b), ToWorld(xf, c), color);
    Segment(ctx, ToWorld(xf, c), ToWorld(xf, a), color);
}

static void DrawHull(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape, uint32_t color)
{
    const m3World* world = ctx->world;
    const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
    for (int32_t e = 0; e < hull->edgeCount; e += 2)
    {
        m3Vec3 a = hull->vertices[hull->edges[e].origin];
        m3Vec3 b = hull->vertices[hull->edges[e + 1].origin];
        Segment(ctx, ToWorld(xf, a), ToWorld(xf, b), color);
    }
}

static void DrawMesh(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape, uint32_t color)
{
    const m3World* world = ctx->world;
    const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
    for (int32_t t = 0; t < mesh->triangleCount; ++t)
    {
        Triangle(ctx, xf, mesh->vertices[mesh->indices[3 * t + 0]],
                 mesh->vertices[mesh->indices[3 * t + 1]], mesh->vertices[mesh->indices[3 * t + 2]],
                 color);
    }
}

static void DrawHeightField(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape,
                            uint32_t color)
{
    const m3World* world = ctx->world;
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
    for (int32_t cz = 0; cz + 1 < hf->nz; ++cz)
    {
        for (int32_t cx = 0; cx + 1 < hf->nx; ++cx)
        {
            if (!m3HeightFieldCellOpen(hf, cx, cz))
            {
                continue; // a hole draws nothing
            }
            m3Vec3 cell[2][3];
            m3HeightFieldCellTris(hf, cx, cz, cell);
            Triangle(ctx, xf, cell[0][0], cell[0][1], cell[0][2], color);
            Triangle(ctx, xf, cell[1][0], cell[1][1], cell[1][2], color);
        }
    }
}

// The merged-box wireframe: what the collision actually sees.
static void DrawVoxels(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape,
                       uint32_t color)
{
    const m3World* world = ctx->world;
    int32_t chunk = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[chunk];
    float cell = world->voxels.voxelData[chunk].cellSize;
    for (int32_t b = 0; b < surface->boxCount; ++b)
    {
        m3Vec3 lo;
        m3Vec3 hi;
        m3VoxelBoxBounds(surface, cell, b, &lo, &hi);
        m3Vec3 c[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            c[k] = (m3Vec3){(k & 1) != 0 ? hi.x : lo.x, (k & 2) != 0 ? hi.y : lo.y,
                            (k & 4) != 0 ? hi.z : lo.z};
        }
        for (int32_t k = 0; k < 12; ++k)
        {
            Segment(ctx, ToWorld(xf, c[s_boxEdges[k][0]]), ToWorld(xf, c[s_boxEdges[k][1]]), color);
        }
    }
}

// An infinite plane draws as a cross patch and a normal whisker at the
// projection of the body origin.
static void DrawPlane(const m3DrawContext* ctx, const m3Transform* xf, int32_t shape,
                      uint32_t color)
{
    m3Vec3 n = ctx->world->shapes.shapeGeom[shape].v;
    m3Vec3 onPlane = m3MulSV3(ctx->world->shapes.shapeGeom[shape].s, n);
    m3Vec3 t1;
    m3Vec3 t2;
    m3MakeTangentBasis(n, &t1, &t2);
    const float extent = 2.0f;
    Segment(ctx, ToWorld(xf, m3Add3(onPlane, m3MulSV3(-extent, t1))),
            ToWorld(xf, m3Add3(onPlane, m3MulSV3(extent, t1))), color);
    Segment(ctx, ToWorld(xf, m3Add3(onPlane, m3MulSV3(-extent, t2))),
            ToWorld(xf, m3Add3(onPlane, m3MulSV3(extent, t2))), color);
    Segment(ctx, ToWorld(xf, onPlane), ToWorld(xf, m3Add3(onPlane, m3MulSV3(0.5f, n))), color);
}

static void DrawShape(const m3DrawContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    uint32_t color = ShapeColor(world, shape, ctx->draw);
    switch (world->shapes.shapeType[shape])
    {
    case m3_sphereShape:
        DrawSphere(ctx, &xf, shape, color);
        break;
    case m3_capsuleShape:
        DrawCapsule(ctx, &xf, shape, color);
        break;
    case m3_hullShape:
        DrawHull(ctx, &xf, shape, color);
        break;
    case m3_meshShape:
        DrawMesh(ctx, &xf, shape, color);
        break;
    case m3_heightFieldShape:
        DrawHeightField(ctx, &xf, shape, color);
        break;
    case m3_voxelChunkShape:
        DrawVoxels(ctx, &xf, shape, color);
        break;
    case m3_planeShape:
        DrawPlane(ctx, &xf, shape, color);
        break;
    default:
        break;
    }
}

// The twelve edges of every fat proxy box; planes have no finite bounds.
static void DrawAabbs(const m3DrawContext* ctx)
{
    const m3World* world = ctx->world;
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] == 0 ||
            world->shapes.shapeType[s] == (uint8_t)m3_planeShape)
        {
            continue;
        }
        double lo[3];
        double hi[3];
        m3ShapeFatAabb(world, s, lo, hi);
        m3Pos3 c[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            c[k] = (m3Pos3){(k & 1) != 0 ? hi[0] : lo[0], (k & 2) != 0 ? hi[1] : lo[1],
                            (k & 4) != 0 ? hi[2] : lo[2]};
        }
        for (int32_t k = 0; k < 12; ++k)
        {
            Segment(ctx, c[s_boxEdges[k][0]], c[s_boxEdges[k][1]], M3_DRAW_COLOR_AABB);
        }
    }
}

// A point per manifold point and a normal whisker scaled by the warm
// impulse: impulse over dt is force, and the host knows dt.
static void DrawContacts(const m3DrawContext* ctx)
{
    const m3World* world = ctx->world;
    int32_t contacts = world->contacts.pairCount + world->contacts.furtherCount;
    for (int32_t i = 0; i < contacts; ++i)
    {
        const m3Manifold* manifold = m3ContactManifold(world, i);
        if (manifold->pointCount == 0)
        {
            continue; // an untouched pair may name a shape destroyed since the step
        }
        uint64_t key = m3ContactKey(world, i);
        int32_t bodyA = world->shapes.shapeBody[(int32_t)(key >> 32)];
        M3_ASSERT(bodyA >= 0); // a touching pair names two live shapes
        const m3Transform* xfA = &world->bodies.transforms[bodyA];
        m3Vec3 rlcA = m3RotateVec3(xfA->q, world->bodies.localCenters[bodyA]);
        for (int32_t k = 0; k < manifold->pointCount; ++k)
        {
            // anchorA is COM-relative in world orientation.
            m3Vec3 anchor = manifold->points[k].anchorA;
            m3Pos3 p = {xfA->p.x + (double)rlcA.x + (double)anchor.x,
                        xfA->p.y + (double)rlcA.y + (double)anchor.y,
                        xfA->p.z + (double)rlcA.z + (double)anchor.z};
            Point(ctx, p, 4.0f, M3_DRAW_COLOR_CONTACT);
            float scale = 0.1f * manifold->points[k].normalImpulse;
            if (scale > 0.0f)
            {
                m3Pos3 tip = {p.x + (double)(manifold->normal.x * scale),
                              p.y + (double)(manifold->normal.y * scale),
                              p.z + (double)(manifold->normal.z * scale)};
                Segment(ctx, p, tip, M3_DRAW_COLOR_CONTACT);
            }
        }
    }
}

static void DrawJoints(const m3DrawContext* ctx)
{
    const m3World* world = ctx->world;
    for (int32_t j = 0; j < world->joints.jointPool.maxIndex; ++j)
    {
        if (world->joints.jointPool.alive[j] == 0)
        {
            continue;
        }
        const m3Transform* xfA = &world->bodies.transforms[world->joints.jointBodyA[j]];
        const m3Transform* xfB = &world->bodies.transforms[world->joints.jointBodyB[j]];
        m3Pos3 a = ToWorld(xfA, world->joints.jointLocalA[j]);
        m3Pos3 b = ToWorld(xfB, world->joints.jointLocalB[j]);
        Point(ctx, a, 5.0f, M3_DRAW_COLOR_JOINT);
        Point(ctx, b, 5.0f, M3_DRAW_COLOR_JOINT);
        Segment(ctx, a, b, M3_DRAW_COLOR_JOINT);
    }
}

static void DrawWire(const m3World* world, const m3DebugDraw* draw)
{
    m3DrawContext ctx = {draw, world};
    for (int32_t s = 0; draw->drawShapes && s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] != 0)
        {
            DrawShape(&ctx, s);
        }
    }
    if (draw->drawAabbs)
    {
        DrawAabbs(&ctx);
    }
    if (draw->drawContacts)
    {
        DrawContacts(&ctx);
    }
    if (draw->drawJoints)
    {
        DrawJoints(&ctx);
    }
}

// --------------------------------------------------------------------
// Solid draw: filled triangles for a lighting viewer. Same read-only
// law, same palette, fixed tessellation counts so twin worlds emit
// identical streams.
// --------------------------------------------------------------------

#define M3_SOLID_SEGMENTS 12
#define M3_SOLID_RINGS    6

typedef struct m3SolidContext
{
    const m3DebugDraw* draw;
    const m3World* world;
} m3SolidContext;

static void SolidTri(const m3SolidContext* ctx, const m3Transform* xf, m3Vec3 a, m3Vec3 b, m3Vec3 c,
                     uint32_t color)
{
    HostTriangle(ctx->draw, ToWorld(xf, a), ToWorld(xf, b), ToWorld(xf, c), color);
}

// A unit-lattitude point on the sphere around `center`.
static m3Vec3 SpherePoint(m3Vec3 center, float radius, int32_t ring, int32_t seg)
{
    float phi = (float)ring * (M3_PI / (float)M3_SOLID_RINGS); // 0..pi
    float theta = (float)seg * (2.0f * M3_PI / (float)M3_SOLID_SEGMENTS);
    m3CosSin cp = m3ComputeCosSin(phi);
    m3CosSin ct = m3ComputeCosSin(theta);
    m3Vec3 dir = {cp.s * ct.c, cp.c, cp.s * ct.s};
    return m3Add3(center, m3MulSV3(radius, dir));
}

static void SolidSphere(const m3SolidContext* ctx, const m3Transform* xf, m3Vec3 center,
                        float radius, uint32_t color)
{
    for (int32_t r = 0; r < M3_SOLID_RINGS; ++r)
    {
        for (int32_t s = 0; s < M3_SOLID_SEGMENTS; ++s)
        {
            m3Vec3 a = SpherePoint(center, radius, r, s);
            m3Vec3 b = SpherePoint(center, radius, r + 1, s);
            m3Vec3 c = SpherePoint(center, radius, r + 1, s + 1);
            m3Vec3 d = SpherePoint(center, radius, r, s + 1);
            if (r > 0)
            {
                SolidTri(ctx, xf, a, d, b, color);
            }
            if (r < M3_SOLID_RINGS - 1)
            {
                SolidTri(ctx, xf, b, d, c, color);
            }
        }
    }
}

// A capsule cap point: hemisphere around `center`, axis-aligned to
// the segment direction through the tangent basis.
static m3Vec3 CapPoint(m3Vec3 center, m3Vec3 axis, m3Vec3 t1, m3Vec3 t2, float radius, int32_t ring,
                       int32_t seg, int32_t rings)
{
    float phi = (float)ring * (0.5f * M3_PI / (float)rings); // 0..pi/2
    float theta = (float)seg * (2.0f * M3_PI / (float)M3_SOLID_SEGMENTS);
    m3CosSin cp = m3ComputeCosSin(phi);
    m3CosSin ct = m3ComputeCosSin(theta);
    m3Vec3 dir =
        m3Add3(m3MulSV3(cp.c, axis), m3Add3(m3MulSV3(cp.s * ct.c, t1), m3MulSV3(cp.s * ct.s, t2)));
    return m3Add3(center, m3MulSV3(radius, dir));
}

static void SolidCapsule(const m3SolidContext* ctx, const m3Transform* xf, m3Vec3 p1, m3Vec3 p2,
                         float radius, uint32_t color)
{
    m3Vec3 axis = m3Normalize3(m3Sub3(p2, p1));
    m3Vec3 t1;
    m3Vec3 t2;
    m3MakeTangentBasis(axis, &t1, &t2);
    const int32_t capRings = 3;
    // The cylinder side.
    for (int32_t s = 0; s < M3_SOLID_SEGMENTS; ++s)
    {
        float thetaA = (float)s * (2.0f * M3_PI / (float)M3_SOLID_SEGMENTS);
        float thetaB = (float)(s + 1) * (2.0f * M3_PI / (float)M3_SOLID_SEGMENTS);
        m3CosSin ca = m3ComputeCosSin(thetaA);
        m3CosSin cb = m3ComputeCosSin(thetaB);
        m3Vec3 ra = m3Add3(m3MulSV3(radius * ca.c, t1), m3MulSV3(radius * ca.s, t2));
        m3Vec3 rb = m3Add3(m3MulSV3(radius * cb.c, t1), m3MulSV3(radius * cb.s, t2));
        m3Vec3 a = m3Add3(p1, ra);
        m3Vec3 b = m3Add3(p2, ra);
        m3Vec3 c = m3Add3(p2, rb);
        m3Vec3 d = m3Add3(p1, rb);
        // Wound to match the caps under the tangent-basis handedness
        // (the winding gate in test_draw holds all of it outward).
        SolidTri(ctx, xf, a, c, b, color);
        SolidTri(ctx, xf, a, d, c, color);
    }
    // Hemisphere caps: p2 along +axis, p1 along -axis.
    m3Vec3 negAxis = m3Neg3(axis);
    for (int32_t r = 0; r < capRings; ++r)
    {
        for (int32_t s = 0; s < M3_SOLID_SEGMENTS; ++s)
        {
            m3Vec3 a2 = CapPoint(p2, axis, t1, t2, radius, r, s, capRings);
            m3Vec3 b2 = CapPoint(p2, axis, t1, t2, radius, r + 1, s, capRings);
            m3Vec3 c2 = CapPoint(p2, axis, t1, t2, radius, r + 1, s + 1, capRings);
            m3Vec3 d2 = CapPoint(p2, axis, t1, t2, radius, r, s + 1, capRings);
            if (r > 0)
            {
                SolidTri(ctx, xf, a2, b2, d2, color);
            }
            SolidTri(ctx, xf, b2, c2, d2, color);
            // The mirror cap winds the other way.
            m3Vec3 a1 = CapPoint(p1, negAxis, t1, t2, radius, r, s, capRings);
            m3Vec3 b1 = CapPoint(p1, negAxis, t1, t2, radius, r + 1, s, capRings);
            m3Vec3 c1 = CapPoint(p1, negAxis, t1, t2, radius, r + 1, s + 1, capRings);
            m3Vec3 d1 = CapPoint(p1, negAxis, t1, t2, radius, r, s + 1, capRings);
            if (r > 0)
            {
                SolidTri(ctx, xf, a1, d1, b1, color);
            }
            SolidTri(ctx, xf, b1, d1, c1, color);
        }
    }
}

static void SolidBoxFaces(const m3SolidContext* ctx, const m3Transform* xf, m3Vec3 lo, m3Vec3 hi,
                          uint32_t color)
{
    m3Vec3 c[8];
    for (int32_t k = 0; k < 8; ++k)
    {
        c[k] = (m3Vec3){(k & 1) != 0 ? hi.x : lo.x, (k & 2) != 0 ? hi.y : lo.y,
                        (k & 4) != 0 ? hi.z : lo.z};
    }
    // Six faces, CCW seen from OUTSIDE (verified by the cross
    // product of each quad's first two edges: +x, -x, +y, -y, +z,
    // -z; the first table was mirrored and Windows culling showed
    // fort interiors through their own walls).
    static const int32_t faces[6][4] = {{1, 3, 7, 5}, {0, 4, 6, 2}, {2, 6, 7, 3},
                                        {0, 1, 5, 4}, {4, 5, 7, 6}, {0, 2, 3, 1}};
    for (int32_t f = 0; f < 6; ++f)
    {
        SolidTri(ctx, xf, c[faces[f][0]], c[faces[f][1]], c[faces[f][2]], color);
        SolidTri(ctx, xf, c[faces[f][0]], c[faces[f][2]], c[faces[f][3]], color);
    }
}

static void DrawShapeSolid(const m3SolidContext* ctx, int32_t shape)
{
    const m3World* world = ctx->world;
    m3Transform xfS = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS;
    uint32_t color = ShapeColor(world, shape, ctx->draw);
    uint8_t type = world->shapes.shapeType[shape];

    if (type == (uint8_t)m3_sphereShape)
    {
        SolidSphere(ctx, xf, world->shapes.shapeGeom[shape].v, world->shapes.shapeGeom[shape].s,
                    color);
        return;
    }
    if (type == (uint8_t)m3_capsuleShape)
    {
        SolidCapsule(ctx, xf, world->shapes.shapeGeom[shape].v, world->shapes.shapeGeom[shape].v2,
                     world->shapes.shapeGeom[shape].s, color);
        return;
    }
    if (type == (uint8_t)m3_hullShape)
    {
        const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
        for (int32_t f = 0; f < hull->faceCount; ++f)
        {
            int32_t start = hull->faceVertStart[f];
            int32_t count = hull->faceVertCounts[f];
            m3Vec3 root = hull->vertices[hull->faceIndices[start]];
            for (int32_t k = 1; k + 1 < count; ++k)
            {
                SolidTri(ctx, xf, root, hull->vertices[hull->faceIndices[start + k]],
                         hull->vertices[hull->faceIndices[start + k + 1]], color);
            }
        }
        return;
    }
    if (type == (uint8_t)m3_meshShape)
    {
        const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
        for (int32_t t = 0; t < mesh->triangleCount; ++t)
        {
            SolidTri(ctx, xf, mesh->vertices[mesh->indices[3 * t + 0]],
                     mesh->vertices[mesh->indices[3 * t + 1]],
                     mesh->vertices[mesh->indices[3 * t + 2]], color);
        }
        return;
    }
    if (type == (uint8_t)m3_heightFieldShape)
    {
        const m3HeightFieldData* hf =
            &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
        for (int32_t cz = 0; cz + 1 < hf->nz; ++cz)
        {
            for (int32_t cx = 0; cx + 1 < hf->nx; ++cx)
            {
                if (!m3HeightFieldCellOpen(hf, cx, cz))
                {
                    continue;
                }
                m3Vec3 cell[2][3];
                m3HeightFieldCellTris(hf, cx, cz, cell);
                SolidTri(ctx, xf, cell[0][0], cell[0][1], cell[0][2], color);
                SolidTri(ctx, xf, cell[1][0], cell[1][1], cell[1][2], color);
            }
        }
        return;
    }
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        const m3VoxelSurface* surface =
            &world->voxels.voxelSurface[world->shapes.shapeVoxelIndex[shape]];
        float cell = world->voxels.voxelData[world->shapes.shapeVoxelIndex[shape]].cellSize;
        for (int32_t b = 0; b < surface->boxCount; ++b)
        {
            m3Vec3 lo;
            m3Vec3 hi;
            m3VoxelBoxBounds(surface, cell, b, &lo, &hi);
            SolidBoxFaces(ctx, xf, lo, hi, color);
        }
        return;
    }
    // Infinite planes are skipped: the viewer owns its ground.
}

static void DrawSolid(const m3World* world, const m3DebugDraw* draw)
{
    m3SolidContext ctx = {draw, world};
    int32_t maxShape = world->shapes.shapePool.maxIndex;
    for (int32_t s = 0; s < maxShape; ++s)
    {
        if (world->shapes.shapePool.alive[s] != 0)
        {
            DrawShapeSolid(&ctx, s);
        }
    }
}

// --- Extras ----------------------------------------------------------

static void ExtraBoxEdges(const m3DebugDraw* draw, const double lo[3], const double hi[3],
                          uint32_t color)
{
    m3Pos3 c[8];
    for (int32_t k = 0; k < 8; ++k)
    {
        c[k] = (m3Pos3){(k & 1) != 0 ? hi[0] : lo[0], (k & 2) != 0 ? hi[1] : lo[1],
                        (k & 4) != 0 ? hi[2] : lo[2]};
    }
    for (int32_t k = 0; k < 12; ++k)
    {
        HostSegment(draw, c[s_boxEdges[k][0]], c[s_boxEdges[k][1]], color);
    }
}

static void DrawExtras(const m3World* world, const m3DebugDraw* draw)
{
    // A fixed island palette, cycled by root slot: twins label the
    // same roots, so twins draw the same stream.
    static const uint32_t palette[8] = {0xFF6B6B, 0x4ECDC4, 0xFFE66D, 0x95E86E,
                                        0xB48BFF, 0xFF9F68, 0x6BC5FF, 0xF078B0};
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    if (draw->drawIslands && draw->drawPoint != NULL)
    {
        for (int32_t i = 0; i < maxBody; ++i)
        {
            if (world->bodies.bodyPool.alive[i] == 0 ||
                world->bodies.types[i] != (uint8_t)m3_dynamicBody ||
                world->bodies.bodyEnabled[i] == 0 || world->bodies.bodyIsland[i] < 0)
            {
                continue;
            }
            m3Vec3 rc = m3RotateVec3(world->bodies.transforms[i].q, world->bodies.localCenters[i]);
            m3Pos3 com = {world->bodies.transforms[i].p.x + (double)rc.x,
                          world->bodies.transforms[i].p.y + (double)rc.y,
                          world->bodies.transforms[i].p.z + (double)rc.z};
            HostPoint(draw, com, 0.15f, palette[world->bodies.bodyIsland[i] & 7]);
        }
    }
    if (draw->drawMassAxes && draw->drawSegment != NULL)
    {
        for (int32_t i = 0; i < maxBody; ++i)
        {
            if (world->bodies.bodyPool.alive[i] == 0 ||
                world->bodies.types[i] != (uint8_t)m3_dynamicBody ||
                world->bodies.bodyEnabled[i] == 0)
            {
                continue;
            }
            m3Quat q = world->bodies.transforms[i].q;
            m3Vec3 rc = m3RotateVec3(q, world->bodies.localCenters[i]);
            m3Pos3 o = {world->bodies.transforms[i].p.x + (double)rc.x,
                        world->bodies.transforms[i].p.y + (double)rc.y,
                        world->bodies.transforms[i].p.z + (double)rc.z};
            static const m3Vec3 axes[3] = {
                {0.5f, 0.0f, 0.0f}, {0.0f, 0.5f, 0.0f}, {0.0f, 0.0f, 0.5f}};
            static const uint32_t axisColors[3] = {0xFF3333, 0x33FF33, 0x3366FF};
            for (int32_t a = 0; a < 3; ++a)
            {
                m3Vec3 d = m3RotateVec3(q, axes[a]);
                m3Pos3 tip = {o.x + (double)d.x, o.y + (double)d.y, o.z + (double)d.z};
                HostSegment(draw, o, tip, axisColors[a]);
            }
        }
    }
    if (draw->drawTreeBoxes && draw->drawSegment != NULL)
    {
        for (int32_t n = 0; n < world->broadphase.tree.capacity; ++n)
        {
            const m3TreeNode* node = &world->broadphase.tree.nodes[n];
            if (node->height <= 0)
            {
                continue; // free slots and leaves: the base walk
                          // already offers the leaf fat bounds
            }
            uint32_t g = 0x30u + 0x18u * (uint32_t)(node->height > 8 ? 8 : node->height);
            uint32_t color = (g << 16) | (g << 8) | (g + 0x10u);
            ExtraBoxEdges(draw, node->lo, node->hi, color);
        }
    }
}

static M3_NOINLINE void WorldDrawWorker(const m3World* world, const m3DebugDraw* draw)
{
    if (world == NULL || draw == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    // The callbacks are host code: a writer they call is refused.
    m3WorldEnter(world);
    if (draw->drawSolidShapes && draw->drawTriangle != NULL)
    {
        DrawSolid(world, draw);
    }
    DrawWire(world, draw);
    DrawExtras(world, draw);
    m3WorldLeave(world);
}

void m3World_Draw(const m3World* world, const m3DebugDraw* draw)
{
    uint64_t env = m3FloatEnvEnter();
    WorldDrawWorker(world, draw);
    m3FloatEnvLeave(env);
}
