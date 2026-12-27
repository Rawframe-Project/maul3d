// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Explosions: an impulse on every body a blast reaches, scaled by the
// area a shape shows the blast and its distance from the center.
//
// Altered from Box3D's physics_world.c and shape.c.
// Theirs: the push of a blast on a shape and the area the shape shows.
// Ours: a blast inside a shape, soft bodies and voxels.
// Their license is in LICENSES/MIT-box3d.txt.

#include "body.h"
#include "body_state.h"
#include "distance.h"
#include "fpenv.h"
#include "journal.h"
#include "manifold.h"
#include "misuse.h"
#include "query.h"
#include "shape_state.h"
#include "voxel.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

#define M3_EXPLOSION_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3ExplosionDef) << 8) ^ 13))

// Projected area of a convex shape onto a plane facing `direction`
// (a unit vector in the shape's local frame): a blast's impulse scales
// with the area the shape shows to the front.
static float ShapeProjectedArea(const m3World* world, int32_t shape, m3Vec3 direction)
{
    uint8_t type = world->shapes.shapeType[shape];
    const m3ShapeGeom* geom = &world->shapes.shapeGeom[shape];
    if (type == (uint8_t)m3_sphereShape)
    {
        return M3_PI * geom->s * geom->s;
    }
    if (type == (uint8_t)m3_capsuleShape)
    {
        m3Vec3 axis = m3Sub3(geom->v2, geom->v);
        float projected = m3Length3(m3Cross3(axis, direction));
        return M3_PI * geom->s * geom->s + 2.0f * geom->s * projected;
    }
    if (type == (uint8_t)m3_hullShape)
    {
        // Fan every face from its first vertex and keep the facing
        // triangles; half the summed cross products is the area.
        const m3HullData* hull = m3ShapeHull(world, shape);
        float area = 0.0f;
        for (int32_t f = 0; f < hull->faceCount; ++f)
        {
            int32_t start = (int32_t)hull->faceVertStart[f];
            int32_t count = (int32_t)hull->faceVertCounts[f];
            m3Vec3 p1 = hull->vertices[hull->faceIndices[start]];
            for (int32_t k = 2; k < count; ++k)
            {
                m3Vec3 p2 = hull->vertices[hull->faceIndices[start + k - 1]];
                m3Vec3 p3 = hull->vertices[hull->faceIndices[start + k]];
                float a = m3Dot3(m3Cross3(m3Sub3(p2, p1), m3Sub3(p3, p1)), direction);
                area += a > 0.0f ? a : 0.0f;
            }
        }
        return 0.5f * area;
    }
    return 0.0f;
}

// Whether the blast touches a shape at all: its body is enabled and the
// blast's filter lets the shape through.
M3_NODISCARD static bool BlastTouches(const m3World* world, const m3ExplosionDef* def,
                                      int32_t shape)
{
    return world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] != 0 &&
           m3FilterPass(def->filter.categoryBits, def->filter.maskBits,
                        world->shapes.shapeCategory[shape], world->shapes.shapeMask[shape]);
}

// A voxel chunk's share of the blast. The carve couples the blast to
// destruction: one call bites the chunk, the fracture sweep frees
// islands, and the fragment events carry the rest to the host.
static void CarveChunk(m3World* world, const m3ExplosionDef* def, int32_t shape)
{
    if (def->voxelCarve > 0.0f && BlastTouches(world, def, shape))
    {
        m3Transform vxf = m3ShapeWorldTransform(world, shape);
        m3Vec3 vlocal = m3InvRotateVec3(vxf.q, (m3Vec3){(float)(def->position.x - vxf.p.x),
                                                        (float)(def->position.y - vxf.p.y),
                                                        (float)(def->position.z - vxf.p.z)});
        // A carve whose surface would pass the box limit leaves the chunk
        // as it was and is counted; the blast's impulses go on.
        (void)m3VoxelCarveSphereInternal(world, shape, vlocal, def->voxelCarve);
    }
}

// The blast's strength at a surface that far from it: full within the
// radius, fading linearly to nothing across the falloff.
static float FalloffScale(const m3ExplosionDef* def, float surface)
{
    float scale = 1.0f;
    if (surface > def->radius && def->falloff > 0.0f)
    {
        scale = (def->radius + def->falloff - surface) / def->falloff;
        scale = scale < 0.0f ? 0.0f : (scale > 1.0f ? 1.0f : scale);
    }
    return scale;
}

// The push of a blast inside one of the body's shapes: the unit
// direction, world frame, from the blast to the body's center of mass,
// so the push spins nothing. False for a blast at the center of mass
// itself, which pushes nothing.
M3_NODISCARD static bool BlastToCenter(const m3World* world, const m3ExplosionDef* def,
                                       int32_t body, m3Vec3* out)
{
    const m3Transform* bxf = &world->bodies.transforms[body];
    m3Vec3 rlc = m3RotateVec3(bxf->q, world->bodies.localCenters[body]);
    m3Vec3 d = {(float)(bxf->p.x - def->position.x) + rlc.x,
                (float)(bxf->p.y - def->position.y) + rlc.y,
                (float)(bxf->p.z - def->position.z) + rlc.z};
    if (!(m3Dot3(d, d) > 1e-10f))
    {
        return false;
    }
    *out = m3Normalize3(d);
    return true;
}

// A convex shape's share of the blast: an impulse on its body when the
// body is dynamic, the blast touches the shape and the shape is in reach.
static void PushShape(m3World* world, const m3ExplosionDef* def, int32_t shape)
{
    int32_t body = world->shapes.shapeBody[shape];
    if (world->bodies.types[body] != (uint8_t)m3_dynamicBody ||
        world->bodies.invMass[body] <= 0.0f || !BlastTouches(world, def, shape))
    {
        return;
    }
    // Work in the shape's local frame so distance and direction stay
    // precise far from the origin.
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    m3Vec3 local = m3InvRotateVec3(xf.q, (m3Vec3){(float)(def->position.x - xf.p.x),
                                                  (float)(def->position.y - xf.p.y),
                                                  (float)(def->position.z - xf.p.z)});
    m3Vec3 scratch[2];
    m3DistanceProxy proxy = m3MakeShapeProxy(world, shape, scratch);
    m3Vec3 point = local;
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = proxy;
    input.proxyB.points = &point;
    input.proxyB.count = 1;
    input.proxyB.radius = 0.0f;
    input.q = m3MakeIdentityQuat();
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.useRadii = false;
    m3DistanceOutput out = m3ShapeDistance(&input);
    float surface = out.distance - proxy.radius;
    if (surface > def->radius + def->falloff)
    {
        return;
    }
    // The blast wakes everything it reaches, sleepers included.
    m3SetAwakeInternal(world, body, 1);
    m3Vec3 direction;
    m3Vec3 contact = point;
    bool inside = !(out.distance > 1e-6f && surface > 1e-6f);
    m3Vec3 toCenter = {0.0f, 0.0f, 0.0f};
    if (!inside)
    {
        direction = m3Normalize3(m3Sub3(out.pointA, point));
        contact = m3Sub3(out.pointA, m3MulSV3(proxy.radius, direction));
    }
    else
    {
        // The blast sits inside the shape, its rounding included.
        if (!BlastToCenter(world, def, body, &toCenter))
        {
            return;
        }
        direction = m3InvRotateVec3(xf.q, toCenter);
    }
    float magnitude = def->impulsePerArea * ShapeProjectedArea(world, shape, direction) *
                      FalloffScale(def, surface);
    if (magnitude != 0.0f)
    {
        if (inside)
        {
            // Along the line through the center of mass: no lever arm.
            m3ApplyLinearImpulseInternal(world, body, m3MulSV3(magnitude, toCenter));
        }
        else
        {
            m3Vec3 impulse = m3MulSV3(magnitude, m3RotateVec3(xf.q, direction));
            m3Vec3 arm = m3RotateVec3(xf.q, contact);
            m3Pos3 at = {xf.p.x + (double)arm.x, xf.p.y + (double)arm.y, xf.p.z + (double)arm.z};
            m3ApplyImpulseAtPointInternal(world, body, impulse, at);
        }
        // The push is an outcome, not a host value: like the step, it
        // leaves the body within the speed limit.
        world->bodies.linearVelocities[body] =
            m3CapSpeed(world->bodies.linearVelocities[body], M3_SPEED_LIMIT);
        world->bodies.angularVelocities[body] =
            m3CapSpeed(world->bodies.angularVelocities[body], M3_SPEED_LIMIT);
    }
}

// One shape's share of the blast: a carve for a voxel chunk, an impulse
// for a convex shape. Meshes, height fields and planes are static
// scenery.
static void ExplodeShape(m3World* world, const m3ExplosionDef* def, int32_t shape)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        CarveChunk(world, def, shape);
    }
    else if (type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape ||
             type == (uint8_t)m3_hullShape)
    {
        PushShape(world, def, shape);
    }
}

bool m3WorldExplodeInternal(m3World* world, const m3ExplosionDef* def)
{
    if (!m3BoundedPos3(def->position) || !m3FiniteF(def->radius) || def->radius < 0.0f ||
        !m3FiniteF(def->falloff) || def->falloff < 0.0f ||
        !m3WithinF(def->impulsePerArea, M3_EXPLOSION_IMPULSE_LIMIT) ||
        !m3FiniteF(def->voxelCarve) || def->voxelCarve < 0.0f ||
        !m3WithinF(def->softPush, M3_RATIO_LIMIT))
    {
        return false;
    }
    double reach = (double)def->radius + (double)def->falloff;
    double extent = reach > (double)def->voxelCarve ? reach : (double)def->voxelCarve;
    double lo[3] = {def->position.x - extent, def->position.y - extent, def->position.z - extent};
    double hi[3] = {def->position.x + extent, def->position.y + extent, def->position.z + extent};
    // Shapes in slot order, not the tree's visit order, which follows the
    // tree's history: impulses on one body sum in a fixed order, and
    // carved chunks emit their fragment events in a fixed order. The
    // blast creates no shape, so the scan sees the shapes it started with.
    const m3Tree* tree = &world->broadphase.tree;
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        int32_t proxy = world->broadphase.proxyIds[s];
        if (world->shapes.shapePool.alive[s] != 0 && proxy != M3_TREE_NULL &&
            m3TreeOverlaps(tree, proxy, lo, hi))
        {
            ExplodeShape(world, def, s);
        }
    }
    // Soft particles: a canonical linear pass over the pool. Verlet
    // has no velocity to poke, so the push lands as a pending kick
    // the next step integrates exactly once.
    if (def->softPush != 0.0f && def->impulsePerArea != 0.0f)
    {
        int32_t maxSoft = world->softBodies.softPool.maxIndex;
        for (int32_t slot = 0; slot < maxSoft; ++slot)
        {
            if (world->softBodies.softPool.alive[slot] == 0)
            {
                continue;
            }
            int32_t count = world->softBodies.softParticleCount[slot];
            int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
            float pr = world->softBodies.softRadius[slot];
            float area = M3_PI * pr * pr;
            for (int32_t i = 0; i < count; ++i)
            {
                int32_t k = base + i;
                if (world->softBodies.softInvMass[k] == 0.0f)
                {
                    continue;
                }
                m3Vec3 d = {(float)(world->softBodies.softPos[k].x - def->position.x),
                            (float)(world->softBodies.softPos[k].y - def->position.y),
                            (float)(world->softBodies.softPos[k].z - def->position.z)};
                float dist = m3Length3(d);
                float surface = dist - pr;
                if (surface > def->radius + def->falloff)
                {
                    continue;
                }
                m3Vec3 direction =
                    dist > 1e-6f ? m3MulSV3(1.0f / dist, d) : (m3Vec3){1.0f, 0.0f, 0.0f};
                float scale = 1.0f;
                if (surface > def->radius && def->falloff > 0.0f)
                {
                    scale = (def->radius + def->falloff - surface) / def->falloff;
                    scale = scale < 0.0f ? 0.0f : (scale > 1.0f ? 1.0f : scale);
                }
                float magnitude = def->impulsePerArea * def->softPush * area * scale;
                world->softBodies.softKick[k] = m3CapSpeed(
                    m3Add3(world->softBodies.softKick[k],
                           m3MulSV3(magnitude * world->softBodies.softInvMass[k], direction)),
                    M3_SPEED_LIMIT);
            }
        }
    }
    return true;
}

m3ExplosionDef m3DefaultExplosionDef(void)
{
    m3ExplosionDef def;
    memset(&def, 0, sizeof(def));
    def.filter = m3DefaultQueryFilter();
    def.radius = 10.0f;
    def.falloff = 5.0f;
    def.impulsePerArea = 0.0f;
    def.voxelCarve = 0.0f;
    def.softPush = 1.0f;
    def.internalValue = M3_EXPLOSION_COOKIE;
    return def;
}

static M3_NOINLINE void WorldExplodeWorker(m3World* world, const m3ExplosionDef* def)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    if (world == NULL || def == NULL || def->internalValue != M3_EXPLOSION_COOKIE)
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    if (!m3WorldExplodeInternal(world, def))
    {
        m3Refuse(world, m3_errorInvalid);
        return; // hostile fields apply nothing and journal nothing
    }
    if (world->recorder.journalActive != 0)
    {
        m3ExplosionDef record;
        memset(&record, 0, sizeof(record));
        m3JournalExplosionDef(&record, def);
        m3JournalRecord(world, m3_opWorldExplode, &record, (int32_t)sizeof(record));
    }
}

void m3World_Explode(m3World* world, const m3ExplosionDef* def)
{
    uint64_t env = m3FloatEnvEnter();
    WorldExplodeWorker(world, def);
    m3FloatEnvLeave(env);
}
