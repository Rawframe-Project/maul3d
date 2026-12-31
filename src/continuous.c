// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Continuous collision. A dynamic body that moved further in a step than
// half its thinnest extent sweeps every shape against what it passed:
// static shapes always, and dynamic and kinematic ones too when it is a
// bullet, with both sweeps in the time of impact. The earliest impact
// pulls the body back to that pose; its velocity stays, and the next
// step's speculative contact turns it into an impulse. An impact at the
// very start is no stop, or a touching body could not slide, and neither is
// one with a face the shape goes along (GoesAlong). A body that
// is past a static face all the same is put back in front of it
// (m3HoldInFront). Bodies go in ascending index order, and the bullets last
// (bullets.c): they see every other body on the way it really went.
//
// Altered from Box3D's solver.c.
// Theirs: which bodies sweep and against what, and that the first impact pulls the body
// back.
// Ours: faces a shape goes along, voxels, meshes, planes, what holds a body in front of
// the ground, and what becomes of a bullet and what it met.
// Their license is in LICENSES/MIT-box3d.txt.

#include "continuous.h"

#include "fast_bodies.h"
#include "further.h"
#include "manifold.h"
#include "pair_search.h"
#include "query.h"
#include "raycast.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

// The sweep of one shape of a body: the body's sweep carried through the
// shape's local transform, so the shape's proxy and pieces, which are in
// its own frame, move where the shape sits. The rotations take the local
// rotation on the right, which keeps their angle and blend, and the
// center of mass is read in the shape's frame.
static m3Sweep ShapeSweep(const m3World* world, int32_t shape, m3Sweep sweep)
{
    if (world->shapes.shapeHasOffset[shape] == 0)
    {
        return sweep;
    }
    m3Quat lq = world->shapes.shapeLocalRot[shape];
    sweep.localCenter =
        m3InvRotateVec3(lq, m3Sub3(sweep.localCenter, world->shapes.shapeLocalPos[shape]));
    sweep.q1 = m3MulQuat(sweep.q1, lq);
    sweep.q2 = m3MulQuat(sweep.q2, lq);
    return sweep;
}

// Of two impacts at the same time the body in the lower slot counts, whatever
// the order they were asked in.
static void TakeImpact(m3Sweeper* sw, const m3TOIInput* input)
{
    m3TOIOutput out = m3TimeOfImpact(input);
    if (out.state == m3_toiStateOverlapped && sw->carrier >= 0)
    {
        // What is near already holds a body that is taken into it, by more than 1 mm. One
        // that lies in it has no normal there, and may go into it as well.
        m3Vec3 way = m3Sub3(m3Sub3(input->sweepB.c2, input->sweepB.c1),
                            m3Sub3(input->sweepA.c2, input->sweepA.c1));
        if (m3Dot3(out.normal, out.normal) < 0.5f || m3Dot3(way, out.normal) < -0.001f)
        {
            sw->fraction = 0.0f;
            sw->met = sw->asked;
        }
        return;
    }
    // After too many looks it is surely clear up to there, and nothing more is known: it
    // stops there, as the rest of its way may lead through a wall.
    bool stops = out.state == m3_toiStateHit || out.state == m3_toiStateFailed;
    if (stops && 0.0f < out.fraction &&
        (out.fraction < sw->fraction || (out.fraction == sw->fraction && sw->asked < sw->met)))
    {
        sw->fraction = out.fraction;
        sw->met = sw->asked;
    }
}

// A fast shape's way over the step: its turn about one axis while its
// body's center of mass goes along a line.
typedef struct ShapeWay
{
    m3DistanceProxy proxy;
    m3Vec3 scratch[2];
    m3Sweep sweep;
    m3Vec3 axis;   // in the shape's frame, unit, or zero without a turn
    float cosTurn; // of the whole turn, at most half a circle
    float sinTurn;
    float faceSlack;  // how far behind a triangle's plane it goes along it
    float solidSlack; // and behind a face of a hull or a box
    bool carried;     // no further than it began and a millimeter more
    m3Vec3 normal;    // the direction asked for last, and its answers
    float lowest;
    float begins;
} ShapeWay;

static void ShapeWayBegin(const m3Sweeper* sw, ShapeWay* way)
{
    const float linearSlop = 0.005f;
    way->proxy = m3MakeShapeProxy(sw->world, sw->shape, way->scratch);
    way->sweep = sw->shapeSweep;
    m3Quat a = way->sweep.q1;
    m3Quat turn = m3MulQuat((m3Quat){-a.x, -a.y, -a.z, a.w}, way->sweep.q2);
    float sign = turn.w < 0.0f ? -1.0f : 1.0f;
    m3Vec3 axis = m3MulSV3(sign, (m3Vec3){turn.x, turn.y, turn.z});
    float sine = m3Length3(axis);
    way->axis = sine > 0.0f ? m3MulSV3(1.0f / sine, axis) : axis;
    way->cosTurn = 1.0f - 2.0f * sine * sine;
    way->sinTurn = 2.0f * sine * sign * turn.w;
    float half = 0.5f * m3ShapeThickness(sw->world, sw->shape);
    way->faceSlack = half;
    way->solidSlack = m3MinF(m3MaxF(0.5f * half, 2.0f * linearSlop), half);
    way->carried = sw->carrier >= 0;
    way->normal = (m3Vec3){0.0f, 0.0f, 0.0f};
    way->lowest = -FLT_MAX;
    way->begins = -FLT_MAX;
}

// The least a shape's points reach along the unit direction n during the
// step, in the sweep's frame. Each point runs an arc about the center of
// mass, whose lowest place counts when the turn gets there. Notes both that and what
// they reach at the start.
static void LowestAlong(ShapeWay* way, m3Vec3 n)
{
    if (n.x == way->normal.x && n.y == way->normal.y && n.z == way->normal.z)
    {
        return;
    }
    m3Vec3 down = m3InvRotateVec3(way->sweep.q1, n);
    float lean = m3Dot3(down, way->axis);
    m3Vec3 across = m3Cross3(down, way->axis);
    float lowest = FLT_MAX;
    float begins = FLT_MAX;
    for (int32_t i = 0; i < way->proxy.count; ++i)
    {
        m3Vec3 r = m3Sub3(way->proxy.points[i], way->sweep.localCenter);
        float start = m3Dot3(down, r);
        float still = lean * m3Dot3(way->axis, r);
        float c = start - still;
        float s = m3Dot3(across, r);
        float reach = sqrtf(c * c + s * s);
        float least = m3MinF(start, still + c * way->cosTurn + s * way->sinTurn);
        if (s <= 0.0f && -c >= way->cosTurn * reach)
        {
            least = still - reach;
        }
        lowest = m3MinF(lowest, least);
        begins = m3MinF(begins, start);
    }
    lowest += m3MinF(m3Dot3(n, way->sweep.c1), m3Dot3(n, way->sweep.c2)) - way->proxy.radius;
    way->normal = n;
    way->lowest = lowest;
    way->begins = begins + m3Dot3(n, way->sweep.c1) - way->proxy.radius;
}

// A shape goes along a face of static ground rather than into it when during
// the whole step no point of it is further behind the face's plane than a
// slack, which is the contacts' to push out. So a ball that rolls or a crate
// that slides goes on over any number of pieces, where each one ahead would
// stop it at its near edge. A triangle answers for itself alone, and the
// side of a post is another one. A face of a hull or a box answers for the
// whole solid, so its slack is the smaller. What is carried along got no push from
// that face in this step, so it goes no deeper than it was.
M3_NODISCARD static bool GoesAlong(ShapeWay* way, const m3Transform* xf, m3Pos3 base, m3Vec3 n,
                                   float offset, float slack)
{
    m3Vec3 at = {(float)(xf->p.x - base.x), (float)(xf->p.y - base.y), (float)(xf->p.z - base.z)};
    m3Vec3 out = m3RotateVec3(xf->q, n);
    LowestAlong(way, out);
    float face = m3Dot3(out, at) + offset;
    float was = m3MaxF(face - way->begins, 0.0f);
    slack = way->carried ? m3MinF(slack, was + 0.001f) : slack;
    return way->lowest - m3Dot3(out, at) >= offset - slack;
}

// The fast body's path in the frame of a target shape (static meshes,
// grids and voxel chunks keep their pieces in their own frame): its
// center of mass moves on a line through the step, carrying the body
// within its reach, up to the earliest impact so far.
static m3SurfacePath SweptPathIn(const m3Sweeper* sw, int32_t target)
{
    const m3World* world = sw->world;
    m3Transform xfS = m3ShapeWorldTransform(world, target);
    const m3Transform* xfT = &xfS;
    const m3Transform* xfF = &world->bodies.transforms[sw->body];
    m3Pos3 start = sw->base;
    m3Vec3 rlc = m3RotateVec3(xfF->q, world->bodies.localCenters[sw->body]);
    m3Pos3 end = {xfF->p.x + (double)rlc.x, xfF->p.y + (double)rlc.y, xfF->p.z + (double)rlc.z};
    if (sw->carrier >= 0)
    {
        // What is carried along still stands where that way begins.
        m3Vec3 way = sw->sweep.c2;
        end = (m3Pos3){start.x + (double)way.x, start.y + (double)way.y, start.z + (double)way.z};
    }
    m3Vec3 c1 =
        m3InvRotateVec3(xfT->q, (m3Vec3){(float)(start.x - xfT->p.x), (float)(start.y - xfT->p.y),
                                         (float)(start.z - xfT->p.z)});
    m3Vec3 c2 =
        m3InvRotateVec3(xfT->q, (m3Vec3){(float)(end.x - xfT->p.x), (float)(end.y - xfT->p.y),
                                         (float)(end.z - xfT->p.z)});
    return (m3SurfacePath){c1, c2, world->bodies.maxExtents[sw->body] + M3_AABB_MARGIN,
                           sw->fraction};
}

// The box a path covers up to its until.
static void PathBox(const m3SurfacePath* path, m3Vec3* lo, m3Vec3* hi)
{
    m3Vec3 c1 = path->start;
    m3Vec3 c2 = m3Add3(c1, m3MulSV3(path->until, m3Sub3(path->end, c1)));
    float pad = path->reach;
    *lo = (m3Vec3){m3MinF(c1.x, c2.x) - pad, m3MinF(c1.y, c2.y) - pad, m3MinF(c1.z, c2.z) - pad};
    *hi = (m3Vec3){m3MaxF(c1.x, c2.x) + pad, m3MaxF(c1.y, c2.y) + pad, m3MaxF(c1.z, c2.z) + pad};
}

// A sweep against a static surface's pieces: its triangles, or a voxel
// chunk's boxes. Only pieces near the fast body's path are gathered, and
// a piece is tried only while it lies in the path up to the earliest
// impact found so far; one past it cannot come earlier.
typedef struct SurfaceSweep
{
    m3Sweeper* sw;
    m3SurfacePath path;
    m3Transform xf; // the target's
    ShapeWay way;
    m3Vec3 scratch[2];
    m3TOIInput input;
} SurfaceSweep;

static void SurfaceSweepBegin(m3Sweeper* sw, int32_t shape, int32_t body, SurfaceSweep* ss)
{
    ss->sw = sw;
    ss->path = SweptPathIn(sw, shape);
    ss->xf = m3ShapeWorldTransform(sw->world, shape);
    ShapeWayBegin(sw, &ss->way);
    ss->input.proxyB = m3MakeShapeProxy(sw->world, sw->shape, ss->scratch);
    ss->input.sweepA =
        ShapeSweep(sw->world, shape, m3BodySweep(sw->world, body, sw->starts, sw->base));
    ss->input.sweepB = sw->shapeSweep;
}

static void SweepPiece(SurfaceSweep* ss, const m3Vec3* points, int32_t count, m3Vec3 lo, m3Vec3 hi)
{
    m3Vec3 pathLo;
    m3Vec3 pathHi;
    PathBox(&ss->path, &pathLo, &pathHi);
    if (hi.x < pathLo.x || lo.x > pathHi.x || hi.y < pathLo.y || lo.y > pathHi.y ||
        hi.z < pathLo.z || lo.z > pathHi.z)
    {
        return;
    }
    ss->input.proxyA = (m3DistanceProxy){points, count, 0.0f};
    ss->input.maxFraction = ss->sw->fraction;
    TakeImpact(ss->sw, &ss->input);
    ss->path.until = ss->sw->fraction;
}

M3_NODISCARD static bool SweepTriangle(const m3Vec3 tri[3], void* context)
{
    m3Vec3 tv[3] = {tri[0], tri[1], tri[2]};
    m3Vec3 lo = {m3MinF(tv[0].x, m3MinF(tv[1].x, tv[2].x)),
                 m3MinF(tv[0].y, m3MinF(tv[1].y, tv[2].y)),
                 m3MinF(tv[0].z, m3MinF(tv[1].z, tv[2].z))};
    m3Vec3 hi = {m3MaxF(tv[0].x, m3MaxF(tv[1].x, tv[2].x)),
                 m3MaxF(tv[0].y, m3MaxF(tv[1].y, tv[2].y)),
                 m3MaxF(tv[0].z, m3MaxF(tv[1].z, tv[2].z))};
    SurfaceSweep* ss = (SurfaceSweep*)context;
    m3Vec3 n = m3Cross3(m3Sub3(tv[1], tv[0]), m3Sub3(tv[2], tv[0]));
    float length = m3Length3(n);
    n = length > 0.0f ? m3MulSV3(1.0f / length, n) : n;
    if (!(length > 0.0f) ||
        !GoesAlong(&ss->way, &ss->xf, ss->sw->base, n, m3Dot3(n, tv[0]), ss->way.faceSlack))
    {
        SweepPiece(ss, tv, 3, lo, hi);
    }
    return true;
}

// Whether the shape goes along one of the six faces of a box. ways has one for each.
M3_NODISCARD static bool GoesAlongBox(ShapeWay ways[6], const SurfaceSweep* ss, m3Vec3 lo,
                                      m3Vec3 hi)
{
    const float faces[6] = {hi.x, -lo.x, hi.y, -lo.y, hi.z, -lo.z};
    bool along = false;
    for (int32_t f = 0; f < 6; ++f)
    {
        float sign = f % 2 == 0 ? 1.0f : -1.0f;
        m3Vec3 n = {f / 2 == 0 ? sign : 0.0f, f / 2 == 1 ? sign : 0.0f, f / 2 == 2 ? sign : 0.0f};
        along =
            along || GoesAlong(&ways[f], &ss->xf, ss->sw->base, n, faces[f], ss->way.solidSlack);
    }
    return along;
}

// Sweeps against a voxel chunk's merged boxes, unextended: the seam
// extension is a contact device, and a bullet must not stop against
// phantom solid behind a thin welded wall. A sweep grazing a seam at
// worst stops a hair early and leaves the rest to the contacts.
static void SweepVoxels(m3Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = world->voxels.voxelData[slot].cellSize;
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    ShapeWay ways[6]; // along +x, -x, +y, -y, +z and -z
    for (int32_t f = 0; f < 6; ++f)
    {
        ways[f] = ss.way;
    }
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&surface->bvh, &ss.path, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 blo;
        m3Vec3 bhi;
        m3VoxelBoxBounds(surface, cell, g, &blo, &bhi);
        if (GoesAlongBox(ways, &ss, blo, bhi))
        {
            continue;
        }
        m3Vec3 corners[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            corners[k] = (m3Vec3){(k & 1) != 0 ? bhi.x : blo.x, (k & 2) != 0 ? bhi.y : blo.y,
                                  (k & 4) != 0 ? bhi.z : blo.z};
        }
        SweepPiece(&ss, corners, 8, blo, bhi);
    }
}

// Sweeps against the mesh triangles near the path, in ascending triangle
// order.
static void SweepMesh(m3Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]], &ss.path,
                        &gather);
    for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
    {
        m3Vec3 tv[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                        mesh->vertices[mesh->indices[3 * t + 1]],
                        mesh->vertices[mesh->indices[3 * t + 2]]};
        (void)SweepTriangle(tv, &ss);
    }
}

// Sweeps against a height field grid's triangles near the path, in
// ascending cell order, as for a mesh.
static void SweepHeightField(m3Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    m3HeightFieldVisitPath(&world->heightFields.hfData[world->shapes.shapeHfIndex[shape]], &ss.path,
                           SweepTriangle, &ss, NULL);
}

// Whether a body is a bullet that this one is not swept against: none is but by what is
// taken along, for which only those that fly free are left out. Where they end is not
// known yet.
M3_NODISCARD static bool SkipsBullet(const m3Sweeper* sw, int32_t body)
{
    return m3IsBullet(sw->world, body) && (sw->carrier < 0 || (sw->marks[body] & m3_markFree) != 0);
}

// Whether the fast shape sweeps against shape at all: only a pair the
// narrowphase would let touch, never a sensor, and moving
// bodies only for a bullet. Static surfaces are always swept.
M3_NODISCARD static bool SweepsAgainst(const m3Sweeper* sw, int32_t shape)
{
    const m3World* world = sw->world;
    int32_t body = world->shapes.shapeBody[shape];
    uint8_t type = world->shapes.shapeType[shape];
    if (SkipsBullet(sw, body) || world->shapes.shapeSensor[shape] != 0 ||
        !m3PairAllowed(world, sw->shape, shape))
    {
        return false;
    }
    if (type == (uint8_t)m3_voxelChunkShape || type == (uint8_t)m3_meshShape ||
        type == (uint8_t)m3_heightFieldShape)
    {
        return true;
    }
    return world->bodies.types[body] == (uint8_t)m3_staticBody || sw->bullet ||
           (sw->carrier >= 0 && sw->carrier != body);
}

// Whether a bullet and a shape moved far against each other for the thinner of
// the two: a slow bullet can be run over, and a small body can fly past the edge
// of a large one. Every other body is only swept when it is fast by itself.
M3_NODISCARD static bool FarApart(const m3Sweeper* sw, int32_t shape)
{
    const m3World* world = sw->world;
    int32_t body = world->shapes.shapeBody[shape];
    if (!sw->bullet || sw->fast)
    {
        return true;
    }
    m3Vec3 way = m3Sub3(sw->sweep.c2, sw->sweep.c1);
    float turn = 0.0f;
    float thin = world->bodies.minExtents[sw->body];
    if (world->bodies.types[body] != (uint8_t)m3_staticBody)
    {
        m3Sweep its = m3BodySweep(world, body, sw->starts, sw->base);
        way = m3Sub3(way, m3Sub3(its.c2, its.c1));
        turn = m3SweepReach(world, body, &its, (m3Vec3){0.0f, 0.0f, 0.0f});
        thin = m3MinF(thin, m3ShapeThickness(world, shape));
    }
    return m3SweepReach(world, sw->body, &sw->sweep, way) + turn > 0.5f * thin;
}

// Whether the shape goes along a face of a static hull.
M3_NODISCARD static bool GoesAlongHull(const m3Sweeper* sw, int32_t shape)
{
    const m3World* world = sw->world;
    if (world->shapes.shapeType[shape] != (uint8_t)m3_hullShape ||
        world->bodies.types[world->shapes.shapeBody[shape]] != (uint8_t)m3_staticBody)
    {
        return false;
    }
    const m3HullData* hull = m3ShapeHull(world, shape);
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    ShapeWay way;
    ShapeWayBegin(sw, &way);
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        if (GoesAlong(&way, &xf, sw->base, hull->faceNormals[f], hull->faceOffsets[f],
                      way.solidSlack))
        {
            return true;
        }
    }
    return false;
}

// The way of a body that is asked. For one that is taken along it is the part of it
// that goes on meanwhile.
static m3Sweep SweepOf(const m3Sweeper* sw, int32_t body)
{
    m3Sweep all = m3BodySweep(sw->world, body, sw->starts, sw->base);
    if (sw->carrier >= 0 && sw->world->bodies.types[body] != (uint8_t)m3_staticBody)
    {
        all.c1 = m3Add3(all.c1, m3MulSV3(sw->from, m3Sub3(all.c2, all.c1)));
        all.q1 = m3GetSweepTransform(&all, sw->from).q;
    }
    return all;
}

M3_NODISCARD static bool SweepCallback(int32_t shape, void* context)
{
    m3Sweeper* sw = (m3Sweeper*)context;
    m3World* world = sw->world;
    int32_t body = world->shapes.shapeBody[shape];
    if ((sw->marked != NULL && (sw->marked[body] & (m3_markStray | m3_markStopped)) == 0) ||
        !SweepsAgainst(sw, shape) || !FarApart(sw, shape))
    {
        return true;
    }
    sw->asked = body;
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        SweepVoxels(sw, shape, body);
        return true;
    }
    if (type == (uint8_t)m3_meshShape)
    {
        SweepMesh(sw, shape, body);
        return true;
    }
    if (type == (uint8_t)m3_heightFieldShape)
    {
        SweepHeightField(sw, shape, body);
        return true;
    }
    if (GoesAlongHull(sw, shape))
    {
        return true;
    }
    m3Vec3 scratchA[2];
    m3Vec3 scratchB[2];
    m3TOIInput input;
    input.proxyA = m3MakeShapeProxy(world, shape, scratchA);
    input.proxyB = m3MakeShapeProxy(world, sw->shape, scratchB);
    input.sweepA = ShapeSweep(world, shape, SweepOf(sw, body));
    input.sweepB = sw->shapeSweep;
    input.maxFraction = sw->fraction;
    TakeImpact(sw, &input);
    return true;
}

// Planes stay out of the tree: conservative advancement against the
// plane's analytic distance, the fast proxy's lowest point minus its
// radius target. A body already within the target at the start belongs
// to the discrete speculative contact; pulling it back to its start
// every step would erase its integration while its velocity stayed.
static void SweepPlane(const m3World* world, m3Sweeper* sw, int32_t planeShape)
{
    double planeOffset;
    m3Vec3 n = m3PlaneWorld(world, planeShape, &planeOffset);
    float offset =
        (float)planeOffset -
        (float)((double)n.x * sw->base.x + (double)n.y * sw->base.y + (double)n.z * sw->base.z);
    m3Vec3 scratch[2];
    m3DistanceProxy proxy = m3MakeShapeProxy(world, sw->shape, scratch);
    const float linearSlop = 0.005f;
    float target = m3MaxF(linearSlop, proxy.radius - linearSlop);
    float tolerance = 0.25f * linearSlop;
    // The gap closes no faster than the travel plus the fastest turn of
    // the farthest point.
    float rate = m3Length3(m3Sub3(sw->sweep.c2, sw->sweep.c1)) +
                 m3SweepAngularRateBound(&sw->sweep) * world->bodies.maxExtents[sw->body];
    if (!(rate > 0.0f))
    {
        return;
    }
    float t = 0.0f;
    for (int32_t iteration = 0; iteration < 25; ++iteration)
    {
        m3Transform xf = m3GetSweepTransform(&sw->shapeSweep, t);
        float lowest = FLT_MAX;
        for (int32_t k = 0; k < proxy.count; ++k)
        {
            m3Vec3 r = m3RotateVec3(xf.q, proxy.points[k]);
            lowest = m3MinF(lowest, n.x * ((float)xf.p.x + r.x) + n.y * ((float)xf.p.y + r.y) +
                                        n.z * ((float)xf.p.z + r.z));
        }
        float gap = lowest - offset;
        if (gap <= 0.0f)
        {
            return; // started behind or overlapped: the contacts own it
        }
        if (gap <= target + tolerance)
        {
            // What is near already holds a body that is taken into it.
            bool into = sw->carrier >= 0 && m3Dot3(m3Sub3(sw->sweep.c2, sw->sweep.c1), n) < -0.001f;
            if ((t > 0.0f || into) && t < sw->fraction)
            {
                sw->fraction = t;
                sw->met = world->shapes.shapeBody[planeShape];
            }
            return;
        }
        t += (gap - target) / rate;
        if (t >= sw->fraction)
        {
            return;
        }
    }
    if (sw->carrier >= 0)
    {
        sw->fraction = t; // up to there it is surely clear
        sw->met = world->shapes.shapeBody[planeShape];
    }
}

// Sweeps one shape of the fast body against the tree and the planes it
// meets.
static void SweepShape(m3Sweeper* sw, int32_t shape)
{
    m3World* world = sw->world;
    sw->shape = shape;
    sw->shapeSweep = ShapeSweep(world, shape, sw->sweep);
    double pad = (double)(world->bodies.maxExtents[sw->body] + M3_AABB_MARGIN);
    m3Pos3 a = sw->base;
    m3Pos3 b = {sw->base.x + (double)sw->sweep.c2.x, sw->base.y + (double)sw->sweep.c2.y,
                sw->base.z + (double)sw->sweep.c2.z};
    double lo[3] = {fmin(a.x, b.x) - pad, fmin(a.y, b.y) - pad, fmin(a.z, b.z) - pad};
    double hi[3] = {fmax(a.x, b.x) + pad, fmax(a.y, b.y) + pad, fmax(a.z, b.z) + pad};
    // Only a bullet sweeps against moving bodies; everything else meets
    // statics and static surfaces, and skips subtrees holding neither.
    uint32_t targets =
        sw->bullet || sw->carrier >= 0 ? 0xFFFFFFFFu : (M3_PROXY_STATIC | M3_PROXY_SURFACE);
    m3TreeQueryMask(&world->broadphase.tree, lo, hi, targets, SweepCallback, sw);
    for (int32_t k = 0; k < world->shapes.planeCount && sw->marked == NULL; ++k)
    {
        int32_t plane = world->shapes.planeShapes[k];
        if (SweepsAgainst(sw, plane) && FarApart(sw, plane))
        {
            SweepPlane(world, sw, plane);
        }
    }
}

// Whether a pair is in a part of the step's list, which is in ascending pair
// order.
M3_NODISCARD static bool Listed(const m3ContactConstraint* list, int32_t from, int32_t to,
                                int32_t pair)
{
    int32_t end = to;
    while (from < to)
    {
        int32_t middle = from + (to - from) / 2;
        bool below = list[middle].manifoldIndex < pair;
        from = below ? middle + 1 : from;
        to = below ? to : middle;
    }
    return from < end && list[from].manifoldIndex == pair;
}

// Whether the step found two shapes touching and has them neither among the
// contacts it solved nor among those it set aside: the host's pre-solve
// callback let them pass, as a one-way platform does.
M3_NODISCARD static bool Vetoed(const m3Sweeper* sw, int32_t shapeA, int32_t shapeB)
{
    const m3Contacts* contacts = &sw->world->contacts;
    uint64_t low = (uint64_t)(shapeA < shapeB ? shapeA : shapeB);
    uint64_t high = (uint64_t)(shapeA < shapeB ? shapeB : shapeA);
    uint64_t key = low << 32 | high;
    int32_t pair = 0;
    for (int32_t to = contacts->pairCount; pair < to;)
    {
        int32_t middle = pair + (to - pair) / 2;
        bool below = contacts->pairKeys[middle] < key;
        pair = below ? middle + 1 : pair;
        to = below ? to : middle;
    }
    if (pair == contacts->pairCount || contacts->pairKeys[pair] != key ||
        contacts->manifolds[pair].pointCount == 0)
    {
        return false;
    }
    const m3ContactPlan* solved = sw->solved;
    return !Listed(solved->constraints, 0, solved->count, pair) &&
           !Listed(solved->constraints, solved->count, solved->listed, pair);
}

// The path of a shape's middle over the step, cast at the static shapes the
// shape sweeps against.
typedef struct MiddleCast
{
    const m3Sweeper* sw;
    m3Pos3 from;
    m3Vec3 path;
    float margin;
    m3CastResult best;
} MiddleCast;

// Static ground that holds a point.
typedef struct PointHeld
{
    const m3Sweeper* sw;
    m3Pos3 point;
    bool held;
} PointHeld;

M3_NODISCARD static bool HoldsPoint(int32_t shape, void* context)
{
    PointHeld* query = (PointHeld*)context;
    const m3World* world = query->sw->world;
    query->held = world->bodies.types[world->shapes.shapeBody[shape]] == (uint8_t)m3_staticBody &&
                  SweepsAgainst(query->sw, shape) && m3PointInShape(world, shape, query->point) &&
                  !Vetoed(query->sw, query->sw->shape, shape);
    return !query->held;
}

// Whether a face lies inside the ground: between two boxes of a voxel
// chunk, two chunks or two bodies side by side, or below a plane or a
// solid it is sunk into. Such a face is no surface, and a middle that comes
// to it is on its way out. The place just in front of it is in solid ground
// then, and still is a little to every side, which a place on the ground's
// surface is not.
M3_NODISCARD static bool InsideGround(const m3Sweeper* sw, const m3CastResult* hit, float margin)
{
    const m3World* world = sw->world;
    m3Pos3 at = m3ShapeWorldTransform(world, hit->shapeId.index1 - 1).p;
    double apart =
        fabs(hit->point.x - at.x) + fabs(hit->point.y - at.y) + fabs(hit->point.z - at.z);
    double off = (double)margin + 4.0 * (double)FLT_EPSILON * apart;
    m3Vec3 n = hit->normal;
    // The corners of a small box: none shares a coordinate with the point,
    // which can lie on the border of two chunks, where each may round it
    // into the other.
    for (int32_t corner = 0; corner < 8; ++corner)
    {
        m3Pos3 p = {hit->point.x + 2.0 * off * (double)n.x + ((corner & 1) != 0 ? off : -off),
                    hit->point.y + 2.0 * off * (double)n.y + ((corner & 2) != 0 ? off : -off),
                    hit->point.z + 2.0 * off * (double)n.z + ((corner & 4) != 0 ? off : -off)};
        PointHeld query = {sw, p, false};
        for (int32_t k = 0; k < world->shapes.planeCount && !query.held; ++k)
        {
            (void)HoldsPoint(world->shapes.planeShapes[k], &query);
        }
        if (!query.held)
        {
            const double box[3] = {p.x, p.y, p.z};
            m3TreeQueryMask(&world->broadphase.tree, box, box, M3_PROXY_STATIC | M3_PROXY_SURFACE,
                            HoldsPoint, &query);
        }
        if (!query.held)
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool MiddleCallback(int32_t shape, void* context)
{
    MiddleCast* cast = (MiddleCast*)context;
    const m3World* world = cast->sw->world;
    if (world->bodies.types[world->shapes.shapeBody[shape]] != (uint8_t)m3_staticBody ||
        !SweepsAgainst(cast->sw, shape))
    {
        return true;
    }
    m3CastResult hit = m3PathMeetsShape(world, shape, cast->from, cast->path, cast->margin);
    // Along a face within rounding is not into it. A middle on the border of
    // two chunks goes up between their sides, which are no ground up there.
    float into = -m3Dot3(cast->path, hit.normal);
    hit.hit = hit.hit && into > 1.0e-5f * m3Length3(cast->path) &&
              !InsideGround(cast->sw, &hit, cast->margin);
    bool first =
        hit.hit &&
        (!cast->best.hit || hit.fraction < cast->best.fraction ||
         (hit.fraction == cast->best.fraction && hit.shapeId.index1 < cast->best.shapeId.index1));
    if (first && !Vetoed(cast->sw, cast->sw->shape, shape))
    {
        cast->best = hit;
    }
    return true;
}

// The middle of a dynamic shape on a body at p and q.
static m3Pos3 ShapeMiddle(const m3World* world, int32_t shape, m3Pos3 p, m3Quat q)
{
    const m3ShapeGeom* g = &world->shapes.shapeGeom[shape];
    uint8_t type = world->shapes.shapeType[shape];
    m3Vec3 middle = g->v;
    if (type == (uint8_t)m3_hullShape)
    {
        middle = m3ShapeHull(world, shape)->unitCom;
    }
    else if (type == (uint8_t)m3_capsuleShape)
    {
        middle = m3MulSV3(0.5f, m3Add3(g->v, g->v2));
    }
    if (world->shapes.shapeHasOffset[shape] != 0)
    {
        middle = m3Add3(world->shapes.shapeLocalPos[shape],
                        m3RotateVec3(world->shapes.shapeLocalRot[shape], middle));
    }
    m3Vec3 r = m3RotateVec3(q, middle);
    return (m3Pos3){p.x + (double)r.x, p.y + (double)r.y, p.z + (double)r.z};
}

// Moves a body by distance along the unit normal n and stops its velocity
// into it, along the axes it may move on. One locked against that stays. The speed left on
// a locked axis is not counted: divided by a small share, it would come back many times over
// along the free ones.
static void PushAlong(m3World* world, int32_t body, m3Vec3 n, float distance)
{
    uint8_t locks = world->bodies.bodyLocks[body];
    m3Vec3 way = {(locks & 1u) != 0 ? 0.0f : n.x, (locks & 2u) != 0 ? 0.0f : n.y,
                  (locks & 4u) != 0 ? 0.0f : n.z};
    float share = (locks & 7u) != 0 ? m3Dot3(way, way) : 1.0f;
    if (share < 0.01f)
    {
        return;
    }
    m3Transform* xf = &world->bodies.transforms[body];
    xf->p.x += (double)(distance / share * way.x);
    xf->p.y += (double)(distance / share * way.y);
    xf->p.z += (double)(distance / share * way.z);
    m3Vec3* v = &world->bodies.linearVelocities[body];
    m3Vec3 stopped = m3Sub3(*v, m3MulSV3(m3MinF(m3Dot3(*v, way), 0.0f) / share, way));
    *v = m3CapSpeed(stopped, M3_SPEED_LIMIT);
}

// Casts one shape's middle from its place at the start to its place now.
// Where that meets a face, lifts the body until the middle is a gap in
// front of it and takes away the velocity into it. True when it lifted.
M3_NODISCARD static bool LiftMiddle(m3Sweeper* sw, int32_t shape, m3Pos3 start)
{
    float gap = 0.25f * m3ShapeThickness(sw->world, shape);
    m3World* world = sw->world;
    const m3Transform* xf = &world->bodies.transforms[sw->body];
    m3Pos3 a = ShapeMiddle(world, shape, start, sw->sweep.q1);
    m3Pos3 b = ShapeMiddle(world, shape, xf->p, xf->q);
    sw->shape = shape;
    MiddleCast cast;
    memset(&cast, 0, sizeof(cast));
    cast.sw = sw;
    cast.from = a;
    cast.path = (m3Vec3){(float)(b.x - a.x), (float)(b.y - a.y), (float)(b.z - a.z)};
    cast.margin = 0.02f * gap;
    double pad = (double)cast.margin;
    double lo[3] = {fmin(a.x, b.x) - pad, fmin(a.y, b.y) - pad, fmin(a.z, b.z) - pad};
    double hi[3] = {fmax(a.x, b.x) + pad, fmax(a.y, b.y) + pad, fmax(a.z, b.z) + pad};
    m3TreeQueryMask(&world->broadphase.tree, lo, hi, M3_PROXY_STATIC | M3_PROXY_SURFACE,
                    MiddleCallback, &cast);
    if (!cast.best.hit)
    {
        return false;
    }
    m3Vec3 n = cast.best.normal;
    float height =
        (float)((b.x - cast.best.point.x) * (double)n.x + (b.y - cast.best.point.y) * (double)n.y +
                (b.z - cast.best.point.z) * (double)n.z);
    float lift = gap - height;
    if (!(lift > 0.0f))
    {
        return false;
    }
    PushAlong(world, sw->body, n, lift);
    return true;
}

// Holds a body in front of static ground. The contacts were found at the
// start and give softly, so within the step a body that touched then can
// sink through what it rests on, or slide under a face that rises beside
// it, and a surface has no inside to push it back out of. No middle of its
// shapes gets past a face: one that would is put a quarter of the shape's
// thickness in front of it, and the body still slides and turns.
// Where the faces leave it no place, it stays where it began. A plane is
// solid all the way down and pushes a body out by itself.
bool m3HoldInFront(m3Sweeper* sw)
{
    enum
    {
        ROUNDS = 4
    };
    m3World* world = sw->world;
    int32_t body = sw->body;
    m3Vec3 center = m3RotateVec3(sw->sweep.q1, world->bodies.localCenters[body]);
    m3Pos3 com = sw->base;
    m3Pos3 start = {com.x - (double)center.x, com.y - (double)center.y, com.z - (double)center.z};
    for (int32_t round = 0; round < ROUNDS; ++round)
    {
        bool lifted = false;
        for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
        {
            if (world->shapes.shapeSensor[s] == 0 && LiftMiddle(sw, s, start))
            {
                lifted = true;
            }
        }
        if (!lifted)
        {
            return round > 0;
        }
    }
    world->bodies.transforms[body].p = start;
    world->bodies.transforms[body].q = sw->sweep.q1;
    return true;
}

// Marks the bodies with a solved contact in which one of their shapes lies
// deeper in a static one than half its own thickness. The middle of a shape
// that moved less than that can only have got past a face it was so deep
// in: any axis overlaps it by its thickness less how near its middle is to
// the face. A plane needs no help.
static void MarkDeepBodies(const m3World* world, const m3ContactPlan* solved, uint8_t* deep)
{
    memset(deep, 0, (size_t)world->bodies.bodyPool.maxIndex);
    for (int32_t i = 0; i < solved->count; ++i)
    {
        const m3ContactConstraint* contact = &solved->constraints[i];
        bool stillA = world->bodies.types[contact->bodyA] == (uint8_t)m3_staticBody;
        int32_t still = stillA ? contact->bodyA : contact->bodyB;
        int32_t body = stillA ? contact->bodyB : contact->bodyA;
        uint64_t key = m3ContactKey(world, contact->manifoldIndex);
        int32_t shapes[2] = {(int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)};
        if (deep[body] != 0 || world->bodies.types[still] != (uint8_t)m3_staticBody ||
            world->shapes.shapeType[shapes[stillA ? 0 : 1]] == (uint8_t)m3_planeShape)
        {
            continue;
        }
        const m3Manifold* manifold = m3ContactManifold(world, contact->manifoldIndex);
        float deepest = 0.0f;
        for (int32_t k = 0; k < manifold->pointCount; ++k)
        {
            deepest = m3MinF(deepest, manifold->points[k].separation);
        }
        deep[body] =
            deepest < 0.0f && deepest <= -0.5f * m3ShapeThickness(world, shapes[stillA ? 1 : 0])
                ? m3_markDeep
                : 0;
    }
}

m3Sweeper m3MakeSweeper(m3World* world, int32_t body, const m3Starts* starts,
                        const m3ContactPlan* solved)
{
    m3Sweeper sw;
    memset(&sw, 0, sizeof(sw));
    sw.solved = solved;
    sw.world = world;
    sw.starts = starts;
    sw.body = body;
    sw.base = m3CenterBefore(world, body, starts);
    sw.fraction = 1.0f;
    sw.met = -1;
    sw.asked = -1;
    sw.carrier = -1;
    sw.fast = false;
    sw.marked = NULL;
    sw.bullet = m3IsBullet(world, body);
    sw.sweep = m3BodySweep(world, body, starts, sw.base);
    return sw;
}

void m3FindImpact(m3Sweeper* sw)
{
    m3World* world = sw->world;
    for (int32_t s = world->bodies.bodyShapeHead[sw->body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (world->shapes.shapeSensor[s] == 0) // a fast sensor blocks nothing
        {
            SweepShape(sw, s);
        }
    }
}

void m3PutBack(const m3Sweeper* sw)
{
    if (sw->fraction < 1.0f)
    {
        m3Transform xf = m3GetSweepTransform(&sw->sweep, sw->fraction);
        m3Transform* to = &sw->world->bodies.transforms[sw->body];
        to->q = xf.q;
        to->p = (m3Pos3){sw->base.x + xf.p.x, sw->base.y + xf.p.y, sw->base.z + xf.p.z};
    }
}

bool m3SolveContinuousPhase(m3World* world, const int32_t* movers, int32_t moverCount,
                            const m3Starts* starts, const m3ContactPlan* solved,
                            const uint8_t* soft, uint8_t* marks, m3BulletHit* hits)
{
    MarkDeepBodies(world, solved, marks);
    bool bullets = m3MarkFastBodies(world, movers, moverCount, starts, solved, soft, marks, hits);
    for (int32_t m = 0; m < moverCount; ++m)
    {
        int32_t i = movers[m];
        if ((marks[i] & (m3_markFast | m3_markDeep)) == 0 ||
            world->bodies.types[i] != (uint8_t)m3_dynamicBody)
        {
            continue;
        }
        m3Sweeper sw = m3MakeSweeper(world, i, starts, solved);
        if ((marks[i] & m3_markFast) != 0)
        {
            sw.fast = true;
            m3FindImpact(&sw);
        }
        if ((marks[i] & m3_markFree) != 0)
        {
            hits[i].met = sw.met; // m3SweepBullets moves it
            hits[i].fraction = sw.fraction;
            continue;
        }
        m3PutBack(&sw);
        bool held = m3HoldInFront(&sw);
        marks[i] |= held || sw.fraction < 1.0f ? m3_markStopped : 0;
        world->bodies.transforms[i].p = m3HoldPosition(world->bodies.transforms[i].p);
    }
    return bullets;
}
