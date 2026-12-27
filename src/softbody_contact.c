// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The particles of a soft body against the shapes of the world. A particle
// that a body pushes out pushes the body as well, by its share.

#include "shape_state.h"
#include "softbody.h"
#include "softbody_cull.h"
#include "softbody_hold.h"
#include "softbody_push.h"
#include "voxel.h"
#include "world_internal.h"

#include <math.h>

// Closest point on segment ab to p. The parameter is clamped before the
// division, so the point is a convex combination of a and b, and a
// zero-length segment gives a.
static m3Vec3 ClosestOnSegment(m3Vec3 p, m3Vec3 a, m3Vec3 b)
{
    m3Vec3 ab = m3Sub3(b, a);
    float t = m3Dot3(m3Sub3(p, a), ab);
    float len2 = m3Dot3(ab, ab);
    if (t <= 0.0f)
    {
        return a;
    }
    if (t >= len2)
    {
        return b;
    }
    return m3Add3(a, m3MulSV3(t / len2, ab));
}

// The nearest to p of the closest points on edges ab, bc and ca; a tie
// keeps the earlier edge.
static m3Vec3 ClosestOnEdges(m3Vec3 p, m3Vec3 a, m3Vec3 b, m3Vec3 c, float* len2Out)
{
    m3Vec3 ends[3][2] = {{a, b}, {b, c}, {c, a}};
    m3Vec3 best = a;
    float bestLen2 = 0.0f;
    for (int32_t e = 0; e < 3; ++e)
    {
        m3Vec3 q = ClosestOnSegment(p, ends[e][0], ends[e][1]);
        m3Vec3 d = m3Sub3(p, q);
        float len2 = m3Dot3(d, d);
        if (e == 0 || len2 < bestLen2)
        {
            best = q;
            bestLen2 = len2;
        }
    }
    *len2Out = bestLen2;
    return best;
}

// Closest point on a triangle to a point. The walk over the regions is the one
// printed in C. Ericson, Real-Time Collision Detection, section 5.1.5; what
// comes after it is ours. The walk's sign tests and its interior
// barycentrics cancel catastrophically on a thin triangle: the region
// can come out wrong and the interior point land far from the closest
// one, or outside the triangle. So the interior answer is kept only when
// its barycentrics are in range and it is no farther than the nearest
// edge, which is computed without cancellation; otherwise the nearest
// edge point is the answer. Each edge region divides only by a positive
// denominator, so a triangle with a repeated corner falls through to the
// edges instead of dividing zero by zero. Every result is a convex
// combination of the corners, so it stays in the triangle up to rounding.
static m3Vec3 ClosestOnTriangle(m3Vec3 p, m3Vec3 a, m3Vec3 b, m3Vec3 c)
{
    m3Vec3 ab = m3Sub3(b, a);
    m3Vec3 ac = m3Sub3(c, a);
    m3Vec3 ap = m3Sub3(p, a);
    float d1 = m3Dot3(ab, ap);
    float d2 = m3Dot3(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f)
    {
        return a;
    }
    m3Vec3 bp = m3Sub3(p, b);
    float d3 = m3Dot3(ab, bp);
    float d4 = m3Dot3(ac, bp);
    if (d3 >= 0.0f && d4 <= d3)
    {
        return b;
    }
    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f && d1 - d3 > 0.0f)
    {
        float v = d1 / (d1 - d3);
        return m3Add3(a, m3MulSV3(v, ab));
    }
    m3Vec3 cp = m3Sub3(p, c);
    float d5 = m3Dot3(ab, cp);
    float d6 = m3Dot3(ac, cp);
    if (d6 >= 0.0f && d5 <= d6)
    {
        return c;
    }
    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f && d2 - d6 > 0.0f)
    {
        float w = d2 / (d2 - d6);
        return m3Add3(a, m3MulSV3(w, ac));
    }
    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f && (d4 - d3) + (d5 - d6) > 0.0f)
    {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return m3Add3(b, m3MulSV3(w, m3Sub3(c, b)));
    }
    float edgeLen2;
    m3Vec3 edge = ClosestOnEdges(p, a, b, c, &edgeLen2);
    float denom = 1.0f / (va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    if (v >= 0.0f && w >= 0.0f && v + w <= 1.0f)
    {
        m3Vec3 inside = m3Add3(a, m3Add3(m3MulSV3(v, ab), m3MulSV3(w, ac)));
        m3Vec3 d = m3Sub3(p, inside);
        if (m3Dot3(d, d) <= edgeLen2)
        {
            return inside;
        }
    }
    return edge;
}

// One particle at one shape.
typedef struct SoftTouch
{
    m3World* world;
    const m3SoftStep* step;
    int32_t particle;
    int32_t shape;
    int32_t body;
    m3Transform xf; // the shape's, anew once its body is pushed
    float radius;
    float mu;
    bool again; // they have met before in this substep
    // A ball in the world that holds all a particle can be pushed out of, its middle
    // and the square of how far from it one is safe. It goes with xf. No limit for
    // the kinds without a bound.
    m3Pos3 middle;
    double safe;
    bool pushed; // the particle has been moved since this was cleared
} SoftTouch;

// Where the shape is by now, and the ball around it.
static void TakePlace(SoftTouch* t)
{
    t->xf = m3ShapeWorldTransform(t->world, t->shape);
    m3Vec3 center;
    float bound =
        m3SoftShapeBound(t->world, t->shape, t->world->shapes.shapeType[t->shape], &center);
    t->safe = HUGE_VAL;
    if (bound >= 0.0f && t->world->softBodies.softCullOff == 0)
    {
        t->safe = m3SoftSafeSquare(center, bound, t->radius);
        m3Vec3 to = m3RotateVec3(t->xf.q, center);
        t->middle =
            (m3Pos3){t->xf.p.x + (double)to.x, t->xf.p.y + (double)to.y, t->xf.p.z + (double)to.z};
    }
}

// Whether the particle is so far off that no test can find it pushed.
M3_NODISCARD static bool IsSafe(const SoftTouch* t)
{
    m3Pos3 p = t->world->softBodies.softPos[t->particle];
    double x = p.x - t->middle.x;
    double y = p.y - t->middle.y;
    double z = p.z - t->middle.z;
    return x * x + y * y + z * z > t->safe;
}

// The particle in the shape's frame.
static m3Vec3 PlaceIn(const SoftTouch* t)
{
    m3Pos3 p = t->world->softBodies.softPos[t->particle];
    m3Vec3 rel = {(float)(p.x - t->xf.p.x), (float)(p.y - t->xf.p.y), (float)(p.z - t->xf.p.z)};
    return m3InvRotateVec3(t->xf.q, rel);
}

// The part of a push out of a body that the particle takes. The two share it by
// how light each is there, as they share the momentum: a jelly on a light crate
// moves the crate, and one on a heavy crate moves itself.
static float PushApart(SoftTouch* t, m3Vec3 n, float depth)
{
    m3World* world = t->world;
    float wp = world->softBodies.softInvMass[t->particle];
    m3TouchBody(world, t->step, t->body);
    if (!m3CanPush(world, t->body))
    {
        return depth;
    }
    m3Vec3 arm = m3ArmTo(world, t->body, world->softBodies.softPos[t->particle]);
    if (!t->again)
    {
        m3NoteMeet(t->step, (m3SoftMeet){t->particle, t->shape, -1});
    }
    float push = depth / (wp + m3InvMassAt(world, t->body, arm, n));
    m3SoftPush pushes = {.body = t->body, .arm = arm, .push = m3MulSV3(-push, n)};
    m3PushBody(world, t->step, &pushes, 1);
    TakePlace(t);
    return wp * push;
}

// Pushes the particle out along n (unit, outward), then the PBD friction rule
// against the shape's friction: tangential motion this substep dies when it is
// smaller than mu times the correction, and shrinks by that budget otherwise.
static void SoftProject(SoftTouch* t, m3Vec3 n, float depth)
{
    m3World* world = t->world;
    int32_t k = t->particle;
    float way = PushApart(t, n, depth);
    t->pushed = true;
    world->softBodies.softPos[k].x += (double)(way * n.x);
    world->softBodies.softPos[k].y += (double)(way * n.y);
    world->softBodies.softPos[k].z += (double)(way * n.z);
    // Within the position limit after every move, so the next substep's
    // velocity and every particle difference stay finite.
    world->softBodies.softPos[k] = m3HoldPosition(world->softBodies.softPos[k]);
    if (t->mu <= 0.0f)
    {
        return;
    }
    m3Vec3 move = {(float)(world->softBodies.softPos[k].x - world->softBodies.softPrev[k].x),
                   (float)(world->softBodies.softPos[k].y - world->softBodies.softPrev[k].y),
                   (float)(world->softBodies.softPos[k].z - world->softBodies.softPrev[k].z)};
    m3Vec3 tang = m3Sub3(move, m3MulSV3(m3Dot3(move, n), n));
    float tl = sqrtf(m3Dot3(tang, tang));
    if (tl < 1.0e-9f)
    {
        return;
    }
    float budget = t->mu * way;
    float scale = tl <= budget ? 1.0f : budget / tl;
    world->softBodies.softPos[k].x -= (double)(tang.x * scale);
    world->softBodies.softPos[k].y -= (double)(tang.y * scale);
    world->softBodies.softPos[k].z -= (double)(tang.z * scale);
    world->softBodies.softPos[k] = m3HoldPosition(world->softBodies.softPos[k]);
}

// Pushes the particle out of one triangle of a mesh or a height field.
M3_NODISCARD static bool SoftTriangle(const m3Vec3 tri[3], void* context)
{
    SoftTouch* t = (SoftTouch*)context;
    m3Vec3 at = PlaceIn(t);
    m3Vec3 d = m3Sub3(at, ClosestOnTriangle(at, tri[0], tri[1], tri[2]));
    float len2 = m3Dot3(d, d);
    if (len2 > 1.0e-12f && len2 < t->radius * t->radius)
    {
        float len = sqrtf(len2);
        SoftProject(t, m3RotateVec3(t->xf.q, m3MulSV3(1.0f / len, d)), t->radius - len);
    }
    return true;
}

// Out of a ball about c, in the shape's frame.
static void TouchBall(SoftTouch* t, m3Vec3 lp, m3Vec3 c, float round)
{
    m3Vec3 d = m3Sub3(lp, c);
    float len = sqrtf(m3Dot3(d, d));
    float gap = len - round - t->radius;
    if (gap < 0.0f && len > 1.0e-9f)
    {
        SoftProject(t, m3RotateVec3(t->xf.q, m3MulSV3(1.0f / len, d)), -gap);
    }
}

static void TouchPlane(SoftTouch* t)
{
    const m3World* world = t->world;
    const m3Transform* xf = &t->xf;
    m3Vec3 n = m3RotateVec3(xf->q, world->shapes.shapeGeom[t->shape].v);
    float offset = world->shapes.shapeGeom[t->shape].s +
                   (float)((double)n.x * xf->p.x + (double)n.y * xf->p.y + (double)n.z * xf->p.z);
    const m3Pos3* p = &world->softBodies.softPos[t->particle];
    float dist =
        (float)((double)n.x * p->x + (double)n.y * p->y + (double)n.z * p->z) - offset - t->radius;
    if (dist < 0.0f)
    {
        SoftProject(t, n, -dist);
    }
}

static void TouchCapsule(SoftTouch* t, m3Vec3 lp)
{
    m3Vec3 a = t->world->shapes.shapeGeom[t->shape].v;
    m3Vec3 ab = m3Sub3(t->world->shapes.shapeGeom[t->shape].v2, a);
    float at = m3Dot3(m3Sub3(lp, a), ab) / m3MaxF(m3Dot3(ab, ab), 1.0e-12f);
    at = at < 0.0f ? 0.0f : (at > 1.0f ? 1.0f : at);
    TouchBall(t, lp, m3Add3(a, m3MulSV3(at, ab)), t->world->shapes.shapeGeom[t->shape].s);
}

// Boxes intern as hulls, so this carries them too. Face planes serve both
// sides: outside within radius of the closest face projects out; inside pushes
// along the least penetrated face. Edge and vertex regions round slightly
// toward the face answer: documented.
static void TouchHull(SoftTouch* t, m3Vec3 lp)
{
    const m3HullData* hull = m3ShapeHull(t->world, t->shape);
    float best = -3.4e38f;
    int32_t bestFace = -1;
    // One face with the particle out of reach is enough.
    float round = t->world->shapes.shapeGeom[t->shape].s;
    for (int32_t f = 0; f < hull->faceCount && best - round - t->radius < 0.0f; ++f)
    {
        float sd = m3Dot3(hull->faceNormals[f], lp) - hull->faceOffsets[f];
        if (sd > best)
        {
            best = sd;
            bestFace = f;
        }
    }
    float gap = best - round - t->radius;
    if (bestFace >= 0 && gap < 0.0f)
    {
        SoftProject(t, m3RotateVec3(t->xf.q, hull->faceNormals[bestFace]), -gap);
    }
}

// Out of the middle of filled voxels.
static void EscapeVoxels(SoftTouch* t, int32_t slot, m3Vec3 lp)
{
    m3Vec3 ln;
    float way;
    if (m3VoxelEscape(t->world, slot, -1, lp, &ln, &way) && way + t->radius > 0.0f)
    {
        // The escape depth is unbounded (a moving chunk can hand a particle the
        // middle of a thick wall), and XPBD turns a one-substep teleport into
        // real velocity: the jelly probe watched a particle leave the rampart
        // at 161 m/s. The rigid world already has the law: depenetration is a
        // SPEED, capped by contactPushMaxSpeed. The particle obeys the same
        // knob and walks out over a few substeps instead of detonating.
        float maxPush = t->world->contactPushMaxSpeed * t->step->h;
        float depth = way + t->radius;
        SoftProject(t, m3RotateVec3(t->xf.q, ln), depth > maxPush ? maxPush : depth);
    }
}

static void TouchVoxels(SoftTouch* t, m3Vec3 lp)
{
    m3World* world = t->world;
    int32_t slot = world->shapes.shapeVoxelIndex[t->shape];
    const m3VoxelChunkData* chunk = &world->voxels.voxelData[slot];
    float cell = chunk->cellSize;
    int32_t cx = m3CellFromF(floorf(lp.x / cell), 2.0e9f);
    int32_t cy = m3CellFromF(floorf(lp.y / cell), 2.0e9f);
    int32_t cz = m3CellFromF(floorf(lp.z / cell), 2.0e9f);
    if (cx >= 0 && cx < 16 && cy >= 0 && cy < 16 && cz >= 0 && cz < 16 &&
        m3VoxelGet(chunk, cx, cy, cz))
    {
        EscapeVoxels(t, slot, lp);
        return;
    }
    // Near the surface: clamp against the merged boxes the BVH hands back
    // around the particle, in ascending box order.
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float radius = t->radius;
    m3Vec3 qlo = {lp.x - radius, lp.y - radius, lp.z - radius};
    m3Vec3 qhi = {lp.x + radius, lp.y + radius, lp.z + radius};
    m3MeshBvhHits boxes;
    m3MeshBvhGather(&surface->bvh, qlo, qhi, &boxes);
    for (int32_t box = m3MeshBvhFirstHit(&boxes); box >= 0; box = m3MeshBvhNextHit(&boxes, box))
    {
        m3Vec3 blo;
        m3Vec3 bhi;
        m3VoxelBoxBounds(surface, cell, box, &blo, &bhi);
        m3Vec3 c = {lp.x < blo.x ? blo.x : (lp.x > bhi.x ? bhi.x : lp.x),
                    lp.y < blo.y ? blo.y : (lp.y > bhi.y ? bhi.y : lp.y),
                    lp.z < blo.z ? blo.z : (lp.z > bhi.z ? bhi.z : lp.z)};
        m3Vec3 d = m3Sub3(lp, c);
        float len2 = m3Dot3(d, d);
        if (len2 > 1.0e-12f && len2 < radius * radius)
        {
            float len = sqrtf(len2);
            SoftProject(t, m3RotateVec3(t->xf.q, m3MulSV3(1.0f / len, d)), radius - len);
            lp = PlaceIn(t);
        }
    }
}

static void TouchTriangles(SoftTouch* t, m3Vec3 lp, bool field)
{
    const m3World* world = t->world;
    float radius = t->radius;
    m3Vec3 qlo = {lp.x - radius, lp.y - radius, lp.z - radius};
    m3Vec3 qhi = {lp.x + radius, lp.y + radius, lp.z + radius};
    if (field)
    {
        m3HeightFieldVisit(&world->heightFields.hfData[world->shapes.shapeHfIndex[t->shape]], qlo,
                           qhi, SoftTriangle, t);
        return;
    }
    const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[t->shape]];
    m3MeshBvhHits tris;
    m3MeshBvhGather(&world->meshes.meshBvh[world->shapes.shapeMeshIndex[t->shape]], qlo, qhi,
                    &tris);
    for (int32_t i = m3MeshBvhFirstHit(&tris); i >= 0; i = m3MeshBvhNextHit(&tris, i))
    {
        const m3Vec3 tri[3] = {mesh->vertices[mesh->indices[3 * i + 0]],
                               mesh->vertices[mesh->indices[3 * i + 1]],
                               mesh->vertices[mesh->indices[3 * i + 2]]};
        (void)SoftTriangle(tri, t);
    }
}

static void TouchShape(SoftTouch* t)
{
    const m3Shapes* shapes = &t->world->shapes;
    m3Vec3 lp = PlaceIn(t);
    switch (shapes->shapeType[t->shape])
    {
    case m3_planeShape:
        TouchPlane(t);
        break;
    case m3_sphereShape:
        TouchBall(t, lp, shapes->shapeGeom[t->shape].v, shapes->shapeGeom[t->shape].s);
        break;
    case m3_capsuleShape:
        TouchCapsule(t, lp);
        break;
    case m3_hullShape:
        TouchHull(t, lp);
        break;
    case m3_voxelChunkShape:
        TouchVoxels(t, lp);
        break;
    case m3_heightFieldShape:
        TouchTriangles(t, lp, true);
        break;
    case m3_meshShape:
        TouchTriangles(t, lp, false);
        break;
    default:
        break;
    }
}

// The box of every particle that shapes push.
static void BoxOf(const m3World* world, const m3SoftHolds* holds, int32_t slot, double lo[3],
                  double hi[3])
{
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    for (int32_t a = 0; a < 3; ++a)
    {
        lo[a] = 1.0e300;
        hi[a] = -1.0e300;
    }
    for (int32_t i = 0; i < world->softBodies.softParticleCount[slot]; ++i)
    {
        if (world->softBodies.softInvMass[base + i] != 0.0f && holds->of[i] == m3_noHold)
        {
            m3SoftGrowBox(lo, hi, world->softBodies.softPos[base + i]);
        }
    }
}

// All particles of a soft body against one shape, and their box grown by where they
// are pushed.
static void CollideShape(m3World* world, const m3SoftStep* step, const m3SoftHolds* holds,
                         int32_t slot, int32_t shape, double lo[3], double hi[3])
{
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    SoftTouch touch = {
        .world = world, .step = step, .shape = shape, .body = world->shapes.shapeBody[shape]};
    touch.radius = world->softBodies.softRadius[slot];
    TakePlace(&touch);
    touch.mu = world->shapes.shapeFriction[shape];
    if (world->softBodies.softCullOff == 0 &&
        m3SoftMisses(world, shape, &touch.xf, touch.radius, lo, hi))
    {
        return; // no particle can reach it this pass
    }
    for (int32_t i = 0; i < world->softBodies.softParticleCount[slot]; ++i)
    {
        int32_t k = base + i;
        if (world->softBodies.softInvMass[k] == 0.0f || holds->of[i] != m3_noHold)
        {
            continue; // one that hangs on a body goes where that goes
        }
        touch.particle = k;
        if (IsSafe(&touch))
        {
            continue;
        }
        touch.pushed = false;
        TouchShape(&touch);
        if (touch.pushed)
        {
            m3SoftGrowBox(lo, hi, world->softBodies.softPos[k]);
        }
    }
}

// The world's surfaces: every particle projects out of every shape
// family through the shared local kernels, ascending shape order,
// friction from the touched shape (the PBD tangential rule). Planes stay
// world-frame; everything else works in body space.
void m3SoftCollideWorld(m3World* world, const m3SoftStep* step, const m3SoftHolds* holds,
                        int32_t slot)
{
    double lo[3];
    double hi[3];
    BoxOf(world, holds, slot, lo, hi);
    const bool cull = world->softBodies.softCullOff == 0;
    for (int32_t shape = 0; shape < world->shapes.shapePool.maxIndex; ++shape)
    {
        // Disabled bodies are ghosts to lattices too.
        if (world->shapes.shapePool.alive[shape] == 0 || world->shapes.shapeSensor[shape] != 0 ||
            world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] == 0)
        {
            continue;
        }
        // A push may have taken a particle out of the box, or a shape into it.
        if (cull && step->near[shape] == 0 && m3SoftBoxHolds(&step->boxes[slot], lo, hi) &&
            !m3IsMoved(world, step, shape))
        {
            continue;
        }
        CollideShape(world, step, holds, slot, shape, lo, hi);
    }
}

void m3SoftMeetAgain(m3World* world, const m3SoftStep* step)
{
    for (int32_t i = 0; i < step->moved->meetCount; ++i)
    {
        const m3SoftMeet* meet = &step->moved->meets[i];
        if (meet->shape < 0)
        {
            m3SoftPairAgain(world, step, meet->particle, meet->other);
            continue;
        }
        SoftTouch touch = {.world = world,
                           .step = step,
                           .particle = meet->particle,
                           .shape = meet->shape,
                           .body = world->shapes.shapeBody[meet->shape],
                           .again = true};
        touch.radius = world->softBodies.softRadius[meet->particle / M3_MAX_SOFTBODY_PARTICLES];
        TakePlace(&touch);
        touch.mu = world->shapes.shapeFriction[meet->shape];
        TouchShape(&touch);
    }
}
