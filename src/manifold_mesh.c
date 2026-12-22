// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Convex shapes against triangle soups: the welded mesh pipeline that
// claims shared edges and vertices once, and its heightfield and
// voxel-surface front ends. The per-triangle kernels live in
// triangle_contact.c.

#include "heightfield_window.h"
#include "manifold.h"
#include "mesh_dense.h"
#include "mesh_weld.h"
#include "shape_state.h"
#include "triangle_contact.h"
#include "voxel.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

#define M3_MESH_CANDIDATE_CAP 64

// Welding: a convex resting across several triangles of one mesh must
// not catch on the edges between them. Face contacts are trusted and
// claim their triangles' edges and vertices; every other contact, on an
// edge or a vertex, waits, and is kept, nearest first, only when its
// feature is still unclaimed or is a genuinely convex edge of the mesh.

typedef struct Claims
{
    int32_t edges[3 * M3_MESH_CANDIDATE_CAP]; // lo * 65536 + hi
    int32_t edgeCount;
    int32_t verts[3 * M3_MESH_CANDIDATE_CAP];
    int32_t vertCount;
} Claims;

// Claims a key; true when it was not claimed before.
M3_NODISCARD static bool Claim(int32_t* keys, int32_t* count, int32_t key)
{
    for (int32_t i = 0; i < *count; ++i)
    {
        if (keys[i] == key)
        {
            return false;
        }
    }
    if (*count < 3 * M3_MESH_CANDIDATE_CAP)
    {
        keys[(*count)++] = key;
    }
    return true;
}

// Claims a triangle's three edges and vertices and returns a bit per
// feature that was new: 1, 2 and 4 for the edges v0v1, v1v2 and v2v0,
// then 8, 16 and 32 for the vertices.
static int32_t ClaimTriangle(Claims* claims, const m3MeshData* mesh, int32_t t)
{
    const uint16_t* v = &mesh->indices[3 * t];
    int32_t fresh = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        int32_t a = v[k];
        int32_t b = v[(k + 1) % 3];
        int32_t key = a < b ? a * 65536 + b : b * 65536 + a;
        fresh |= Claim(claims->edges, &claims->edgeCount, key) ? 1 << k : 0;
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        fresh |= Claim(claims->verts, &claims->vertCount, v[k]) ? 8 << k : 0;
    }
    return fresh;
}

// A bit per edge of triangle t that one of the ghosts among the contacts
// shares: the ghosts are the triangles from own on. Asked with the contacts
// that come before t's, those of a face or nearer ones: the ground under
// the shape goes on through such an edge, and a second contact on it, with
// a normal of its own, would only kick the shape. One mesh needs no such
// rule, as its manifold keeps a single normal.
static uint8_t EdgesHeldByGhosts(const m3MeshData* mesh, const m3MeshCandidate* contacts,
                                 int32_t count, int32_t own, int32_t t)
{
    const uint16_t* v = &mesh->indices[3 * t];
    uint8_t held = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        if (contacts[i].triIndex < own)
        {
            continue;
        }
        const uint16_t* g = &mesh->indices[3 * contacts[i].triIndex];
        for (int32_t k = 0; k < 3; ++k)
        {
            uint16_t a = v[k];
            uint16_t b = v[(k + 1) % 3];
            bool shared =
                (g[0] == a || g[1] == a || g[2] == a) && (g[0] == b || g[1] == b || g[2] == b);
            held |= (uint8_t)(shared ? 1 << k : 0);
        }
    }
    return held;
}

// Nearest first, the lower triangle on ties.
static void SortWaiting(m3MeshCandidate* waiting, int32_t count)
{
    for (int32_t a = 0; a < count; ++a)
    {
        int32_t best = a;
        for (int32_t b = a + 1; b < count; ++b)
        {
            const m3TriManifold* lb = &waiting[b].local;
            const m3TriManifold* lbest = &waiting[best].local;
            if (lb->dist2 < lbest->dist2 ||
                (lb->dist2 == lbest->dist2 && waiting[b].triIndex < waiting[best].triIndex))
            {
                best = b;
            }
        }
        m3MeshCandidate swap = waiting[a];
        waiting[a] = waiting[best];
        waiting[best] = swap;
    }
}

// Whether a contact with a triangle the shape lies beside stands: one of
// the accepted contacts has to push roughly the same way, or none of them
// has a say.
M3_NODISCARD static bool BesideStands(const m3MeshCandidate* accepted, int32_t count,
                                      const m3TriManifold* local)
{
    int32_t against = 0;
    for (int32_t k = 0; k < count; ++k)
    {
        const m3TriManifold* other = &accepted[k].local;
        if (m3Dot3(other->normal, local->normal) > 0.5f)
        {
            return true;
        }
        against += m3MeshContactHasSay(other) ? 1 : 0;
    }
    return against == 0;
}

// Accepts the waiting contacts beside the shape that stand against those
// accepted before them. Returns the new count, or -1 when there are more
// than fit.
static int32_t AcceptBeside(m3MeshCandidate* accepted, int32_t acceptedCount,
                            const m3MeshCandidate* waiting, int32_t waitingCount)
{
    int32_t settled = acceptedCount;
    for (int32_t k = 0; k < waitingCount; ++k)
    {
        if (waiting[k].local.feature == M3_TRI_FEATURE_BESIDE &&
            BesideStands(accepted, settled, &waiting[k].local))
        {
            if (acceptedCount == M3_MESH_CANDIDATE_CAP)
            {
                return -1;
            }
            accepted[acceptedCount++] = waiting[k];
        }
    }
    return acceptedCount;
}

// Runs every candidate triangle and lists its contact, trusted or waiting.
// False when there are more of either than fit.
M3_NODISCARD static bool ListContacts(const m3MeshData* mesh, const m3MeshBvhHits* gather,
                                      const m3MeshGhosts* ghosts, const m3MeshProbe* probe,
                                      m3MeshCandidate* trusted, int32_t* trustedCount,
                                      m3MeshCandidate* waiting, int32_t* waitingCount)
{
    int32_t t = gather != NULL ? m3MeshBvhFirstHit(gather) : 0;
    while (t >= 0 && t < mesh->triangleCount)
    {
        m3MeshCandidate cand;
        if (m3MakeMeshCandidate(mesh, ghosts, probe, t, &cand))
        {
            bool trust = m3TrustedMeshContact(&cand.local);
            int32_t* count = trust ? trustedCount : waitingCount;
            if (*count == M3_MESH_CANDIDATE_CAP)
            {
                return false;
            }
            (trust ? trusted : waiting)[(*count)++] = cand;
        }
        t = gather != NULL ? m3MeshBvhNextHit(gather, t) : t + 1;
    }
    return true;
}

// Welds the listed contacts: the trusted ones first, then the waiting ones
// that survive the claims. Returns how many contacts were accepted, or -1
// when there are more than fit.
static int32_t WeldTriangles(const m3MeshData* mesh, const m3MeshBvhHits* gather,
                             const m3MeshGhosts* ghosts, const m3MeshProbe* probe,
                             m3MeshCandidate* accepted)
{
    m3MeshCandidate waiting[M3_MESH_CANDIDATE_CAP];
    int32_t acceptedCount = 0;
    int32_t waitingCount = 0;
    if (!ListContacts(mesh, gather, ghosts, probe, accepted, &acceptedCount, waiting,
                      &waitingCount))
    {
        return -1;
    }
    Claims claims;
    claims.edgeCount = 0;
    claims.vertCount = 0;
    for (int32_t k = 0; k < acceptedCount; ++k)
    {
        (void)ClaimTriangle(&claims, mesh, accepted[k].triIndex);
    }
    int32_t trustedCount = acceptedCount;
    SortWaiting(waiting, waitingCount);
    for (int32_t k = 0; k < waitingCount; ++k)
    {
        if (waiting[k].local.feature == M3_TRI_FEATURE_BESIDE)
        {
            continue;
        }
        int32_t t = waiting[k].triIndex;
        int32_t fresh = ClaimTriangle(&claims, mesh, t);
        uint8_t convex = mesh->edgeFlags[t];
        if (t < ghosts->own && waiting[k].local.feature != M3_TRI_FEATURE_HULL_FACE)
        {
            // A hull touches along edges, and a nearer contact elsewhere on
            // it does not stand for this one; a round shape's does.
            int32_t own = ghosts->own;
            uint8_t held = EdgesHeldByGhosts(mesh, accepted, trustedCount, own, t);
            held |= probe->hull == NULL ? EdgesHeldByGhosts(mesh, waiting, k, own, t) : 0;
            convex &= (uint8_t)~held;
        }
        if (m3WaitingContactSurvives(waiting[k].local.feature, convex, fresh))
        {
            if (acceptedCount == M3_MESH_CANDIDATE_CAP)
            {
                return -1;
            }
            accepted[acceptedCount++] = waiting[k];
        }
    }
    return AcceptBeside(accepted, acceptedCount, waiting, waitingCount);
}

// The points a manifold is made of, in the mesh's frame.
typedef struct MeshPoints
{
    const m3Vec3* point; // midway between the surfaces
    const float* sep;
    const uint16_t* id;
    const uint16_t* material;
    int32_t count;
} MeshPoints;

// Which pair a mesh contact is for.
typedef struct MeshPair
{
    const m3Transform* xfM;
    int32_t meshShape;
    int32_t otherShape;
    int meshIsA;
} MeshPair;

// Writes the manifold: four of the points spread over the patch, in
// ascending id. Each midway point splits into both anchors along the
// normal.
static void WriteMeshManifold(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                              m3Vec3 normal, const MeshPoints* from)
{
    const m3Transform* xfM = pair->xfM;
    const m3Vec3* point = from->point;
    const float* sep = from->sep;
    const uint16_t* id = from->id;
    int32_t kept[M3_MANIFOLD_MAX_POINTS];
    int32_t keptCount = m3ReduceContactPoints(point, sep, from->count, normal, kept);
    for (int32_t a = 0; a < keptCount; ++a)
    {
        for (int32_t b = a + 1; b < keptCount; ++b)
        {
            if (id[kept[b]] < id[kept[a]])
            {
                int32_t swap = kept[a];
                kept[a] = kept[b];
                kept[b] = swap;
            }
        }
    }
    int32_t meshBody = world->shapes.shapeBody[pair->meshShape];
    int32_t otherBody = world->shapes.shapeBody[pair->otherShape];
    m3Vec3 nWorld = m3RotateVec3(xfM->q, normal); // mesh toward shape
    fresh->normal = pair->meshIsA ? nWorld : m3Neg3(nWorld);
    fresh->pointCount = keptCount;
    for (int32_t k = 0; k < keptCount; ++k)
    {
        int32_t c = kept[k];
        m3Vec3 pw = m3RotateVec3(xfM->q, point[c]);
        double px = xfM->p.x + (double)pw.x;
        double py = xfM->p.y + (double)pw.y;
        double pz = xfM->p.z + (double)pw.z;
        float half = 0.5f * sep[c];
        m3Vec3 onMesh =
            m3AnchorFromCom(world, meshBody, px - (double)(nWorld.x * half),
                            py - (double)(nWorld.y * half), pz - (double)(nWorld.z * half));
        m3Vec3 onOther =
            m3AnchorFromCom(world, otherBody, px + (double)(nWorld.x * half),
                            py + (double)(nWorld.y * half), pz + (double)(nWorld.z * half));
        fresh->points[k].anchorA = pair->meshIsA ? onMesh : onOther;
        fresh->points[k].anchorB = pair->meshIsA ? onOther : onMesh;
        fresh->points[k].separation = sep[c];
        fresh->points[k].id = id[c];
        fresh->points[k].flags = from->material[c];
    }
}

// Emits one manifold: the points of the accepted contacts whose normals
// agree with the deepest one's.
static void EmitMeshManifold(const m3World* world, m3Manifold* fresh, const m3MeshData* mesh,
                             const m3MeshCandidate* accepted, int32_t count, const MeshPair* pair)
{
    int32_t rep = 0;
    float deepest = FLT_MAX;
    for (int32_t k = 0; k < count; ++k)
    {
        for (int32_t p = 0; p < accepted[k].local.pointCount; ++p)
        {
            float sep = accepted[k].local.separation[p];
            if (sep < deepest || (sep == deepest && accepted[k].triIndex < accepted[rep].triIndex))
            {
                deepest = sep;
                rep = k;
            }
        }
    }
    m3Vec3 normal = accepted[rep].local.normal;
    enum
    {
        POINT_CAP = M3_MANIFOLD_MAX_POINTS * M3_MESH_CANDIDATE_CAP
    };
    m3Vec3 point[POINT_CAP];
    float sep[POINT_CAP];
    uint16_t id[POINT_CAP];
    uint16_t material[POINT_CAP];
    int32_t n = 0;
    for (int32_t k = 0; k < count && n < POINT_CAP; ++k)
    {
        const m3TriManifold* local = &accepted[k].local;
        for (int32_t p = 0;
             p < local->pointCount && n < POINT_CAP && m3Dot3(local->normal, normal) >= 0.99f; ++p)
        {
            point[n] = local->point[p];
            sep[n] = local->separation[p];
            id[n] = (uint16_t)((accepted[k].triIndex << 2) | local->localId[p]);
            // The material group rides the point flags; a material-free
            // mesh writes zeros.
            material[n] = mesh->materialCount > 0
                              ? (uint16_t)(mesh->triMaterials[accepted[k].triIndex] << 12)
                              : 0;
            n += 1;
        }
    }
    WriteMeshManifold(world, fresh, pair, normal, &(MeshPoints){point, sep, id, material, n});
}

// Writes the manifold of a dense pass.
static void EmitDense(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                      const m3DenseManifold* dense)
{
    m3Vec3 point[M3_DENSE_WAYS + 1];
    float sep[M3_DENSE_WAYS + 1];
    uint16_t id[M3_DENSE_WAYS + 1];
    uint16_t material[M3_DENSE_WAYS + 1];
    int32_t n = m3DensePoints(dense, point, sep, id, material);
    if (n > 0)
    {
        WriteMeshManifold(world, fresh, pair, dense->normal,
                          &(MeshPoints){point, sep, id, material, n});
    }
}

static void WeldDense(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                      const m3DenseSurface* surface)
{
    m3DenseManifold dense;
    m3DenseBegin(&dense);
    do
    {
        if (surface->hf != NULL)
        {
            m3DenseAddWindow(&dense, surface);
        }
        else
        {
            m3DenseAddMesh(&dense, surface);
        }
    } while (m3DenseAgain(&dense));
    EmitDense(world, fresh, pair, &dense);
}

// Welds with a list of the contacts. False when they do not fit it. Kept
// out of line, so its list is off the stack before a dense pass begins.
M3_NODISCARD static bool WeldListed(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                                    const m3DenseSurface* surface)
{
    m3MeshCandidate accepted[M3_MESH_CANDIDATE_CAP];
    int32_t welded =
        WeldTriangles(surface->mesh, surface->gather, surface->ghosts, surface->probe, accepted);
    int32_t count = 0;
    for (int32_t k = 0; k < welded; ++k)
    {
        if (accepted[k].triIndex < surface->ghosts->own)
        {
            accepted[count++] = accepted[k];
        }
    }
    if (count > 0)
    {
        EmitMeshManifold(world, fresh, surface->mesh, accepted, count, pair);
    }
    return welded >= 0;
}

void m3CollideMeshConvex(m3World* world, m3Manifold* fresh, int32_t meshShape, int32_t otherShape,
                         int meshIsA)
{
    int32_t meshIndex = world->shapes.shapeMeshIndex[meshShape];
    const m3MeshData* mesh = &world->meshes.meshData[meshIndex];
    m3Transform xfM = m3ShapeWorldTransform(world, meshShape);
    m3MeshProbe probe = m3MakeMeshProbe(world, &xfM, otherShape);
    m3MeshGhosts ghosts;
    ghosts.own = mesh->triangleCount;
    ghosts.window = NULL;
    float reach = probe.radius + M3_SPECULATIVE_DISTANCE;
    m3Vec3 lo = {probe.lo.x - reach, probe.lo.y - reach, probe.lo.z - reach};
    m3Vec3 hi = {probe.hi.x + reach, probe.hi.y + reach, probe.hi.z + reach};
    // The BVH prunes in ascending triangle order, so the accepted sequence
    // matches a full scan.
    m3MeshBvhHits gather;
    m3MeshBvhGather(&world->meshes.meshBvh[meshIndex], lo, hi, &gather);
    m3DenseSurface surface = {.mesh = mesh, .gather = &gather, .ghosts = &ghosts, .probe = &probe};
    MeshPair pair = {&xfM, meshShape, otherShape, meshIsA};
    if (!WeldListed(world, fresh, &pair, &surface))
    {
        WeldDense(world, fresh, &pair, &surface);
    }
}

// Lays out one window of the field and what a pass over it needs.
static void OpenWindow(const m3World* world, const MeshPair* pair, const m3MeshProbe* probe,
                       m3HfCells cells, m3HfWindowBuffer* buffer, m3MeshData* window,
                       m3MeshGhosts* ghosts, m3DenseSurface* surface)
{
    ghosts->own =
        m3HeightFieldWindow(world, pair->meshShape, pair->otherShape, cells, buffer, window);
    ghosts->window = buffer;
    for (int32_t f = 0; f < buffer->ghostFieldCount; ++f)
    {
        ghosts->probes[f] = m3MakeMeshProbe(world, &buffer->ghostXf[f], pair->otherShape);
    }
    *surface = (m3DenseSurface){
        .mesh = window,
        .ghosts = ghosts,
        .probe = probe,
        .hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[pair->meshShape]],
        .first = cells,
        .own = cells,
    };
}

static void WeldWindow(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                       const m3MeshProbe* probe, m3HfCells cells)
{
    m3HfWindowBuffer buffer;
    m3MeshData window;
    m3MeshGhosts ghosts;
    m3DenseSurface surface;
    OpenWindow(world, pair, probe, cells, &buffer, &window, &ghosts, &surface);
    if (!WeldListed(world, fresh, pair, &surface))
    {
        WeldDense(world, fresh, pair, &surface);
    }
}

static int32_t LeastOf(int32_t a, int32_t b)
{
    return a < b ? a : b;
}

// The window that answers for the cells own, with a ring of cells around
// them that only claims.
static void AddWindow(m3DenseManifold* dense, const m3World* world, const MeshPair* pair,
                      const m3MeshProbe* probe, m3HfCells own)
{
    const m3HeightFieldData* hf =
        &world->heightFields.hfData[world->shapes.shapeHfIndex[pair->meshShape]];
    m3HfCells cells = {own.x0 > 0 ? own.x0 - 1 : 0, own.x1 < hf->nx - 2 ? own.x1 + 1 : own.x1,
                       own.z0 > 0 ? own.z0 - 1 : 0, own.z1 < hf->nz - 2 ? own.z1 + 1 : own.z1};
    m3HfWindowBuffer buffer;
    m3MeshData window;
    m3MeshGhosts ghosts;
    m3DenseSurface surface;
    OpenWindow(world, pair, probe, cells, &buffer, &window, &ghosts, &surface);
    surface.own = own;
    m3DenseAddWindow(dense, &surface);
}

// Whether the ground of these cells lies wholly below or above the shape's
// reach, so none of its triangles can touch.
M3_NODISCARD static bool OutOfReach(const m3HeightFieldData* hf, const m3MeshProbe* probe,
                                    m3HfCells cells)
{
    float lowest = FLT_MAX;
    float highest = -FLT_MAX;
    for (int32_t z = cells.z0; z <= cells.z1 + 1; ++z)
    {
        for (int32_t x = cells.x0; x <= cells.x1 + 1; ++x)
        {
            float height = hf->heights[z * hf->nx + x];
            lowest = m3MinF(lowest, height);
            highest = m3MaxF(highest, height);
        }
    }
    float reach = probe->radius + M3_SPECULATIVE_DISTANCE;
    return highest + reach < probe->lo.y || lowest - reach > probe->hi.y;
}

// A shape over more cells than a window holds: window after window, whose
// seams weld as the rest does.
static void WeldWindows(const m3World* world, m3Manifold* fresh, const MeshPair* pair,
                        const m3MeshProbe* probe, m3HfCells range)
{
    const m3HeightFieldData* hf =
        &world->heightFields.hfData[world->shapes.shapeHfIndex[pair->meshShape]];
    const int32_t step = M3_HF_WINDOW - 2;
    int32_t across = (range.x1 - range.x0) / step + 1;
    int32_t count = across * ((range.z1 - range.z0) / step + 1);
    m3DenseManifold dense;
    m3DenseBegin(&dense);
    do
    {
        for (int32_t k = 0; k < count; ++k)
        {
            int32_t x = range.x0 + step * (k % across);
            int32_t z = range.z0 + step * (k / across);
            m3HfCells own = {x, LeastOf(x + step - 1, range.x1), z,
                             LeastOf(z + step - 1, range.z1)};
            if (!OutOfReach(hf, probe, own))
            {
                AddWindow(&dense, world, pair, probe, own);
            }
        }
    } while (m3DenseAgain(&dense));
    EmitDense(world, fresh, pair, &dense);
}

// Native heightfield versus convex: clip the convex's reach to a cell
// window (a one-cell halo keeps the interior edge flags correct at the
// window rim), lay the window out as a small mesh in the heightfield
// frame with the neighboring fields' cells around it
// (heightfield_window.c), and run the SAME welded pipeline. Window ids are
// window-local, so the warm carry resets when the window shifts a cell:
// deterministic, documented.
void m3CollideHeightFieldConvex(m3World* world, m3Manifold* fresh, int32_t hfShape,
                                int32_t otherShape, int hfIsA)
{
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[hfShape]];
    m3Transform xfHv = m3ShapeWorldTransform(world, hfShape);
    m3Transform xfOv = m3ShapeWorldTransform(world, otherShape);
    m3Quat conjH = {-xfHv.q.x, -xfHv.q.y, -xfHv.q.z, xfHv.q.w};
    m3Quat qRel = m3MulQuat(conjH, xfOv.q);
    m3Vec3 dp = {(float)(xfOv.p.x - xfHv.p.x), (float)(xfOv.p.y - xfHv.p.y),
                 (float)(xfOv.p.z - xfHv.p.z)};
    m3Vec3 pRel = m3InvRotateVec3(xfHv.q, dp);

    // The convex's bounds in the heightfield frame (the core's own
    // recipe, repeated here only to pick the window).
    uint8_t otherType = world->shapes.shapeType[otherShape];
    float radius = world->shapes.shapeGeom[otherShape].s;
    m3Vec3 boundLo;
    m3Vec3 boundHi;
    if (otherType == (uint8_t)m3_hullShape)
    {
        const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[otherShape]];
        boundLo = (m3Vec3){3.4e38f, 3.4e38f, 3.4e38f};
        boundHi = (m3Vec3){-3.4e38f, -3.4e38f, -3.4e38f};
        for (int32_t v = 0; v < hull->vertexCount; ++v)
        {
            m3Vec3 pt = m3Add3(m3RotateVec3(qRel, hull->vertices[v]), pRel);
            boundLo.x = m3MinF(boundLo.x, pt.x);
            boundLo.y = m3MinF(boundLo.y, pt.y);
            boundLo.z = m3MinF(boundLo.z, pt.z);
            boundHi.x = m3MaxF(boundHi.x, pt.x);
            boundHi.y = m3MaxF(boundHi.y, pt.y);
            boundHi.z = m3MaxF(boundHi.z, pt.z);
        }
        radius = 0.0f;
    }
    else if (otherType == (uint8_t)m3_sphereShape)
    {
        m3Vec3 c = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        boundLo = c;
        boundHi = c;
    }
    else
    {
        m3Vec3 c1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        m3Vec3 c2 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v2), pRel);
        boundLo.x = m3MinF(c1.x, c2.x);
        boundLo.y = m3MinF(c1.y, c2.y);
        boundLo.z = m3MinF(c1.z, c2.z);
        boundHi.x = m3MaxF(c1.x, c2.x);
        boundHi.y = m3MaxF(c1.y, c2.y);
        boundHi.z = m3MaxF(c1.z, c2.z);
    }
    float reach = radius + M3_SPECULATIVE_DISTANCE;

    float inv = 1.0f / hf->cellSize;
    int32_t cx0 = m3CellFromF(floorf((boundLo.x - reach) * inv), 2.0e9f) - 1; // the halo cell
    int32_t cx1 = m3CellFromF(floorf((boundHi.x + reach) * inv), -2.0e9f) + 1;
    int32_t cz0 = m3CellFromF(floorf((boundLo.z - reach) * inv), 2.0e9f) - 1;
    int32_t cz1 = m3CellFromF(floorf((boundHi.z + reach) * inv), -2.0e9f) + 1;
    cx0 = cx0 < 0 ? 0 : cx0;
    cz0 = cz0 < 0 ? 0 : cz0;
    cx1 = cx1 > hf->nx - 2 ? hf->nx - 2 : cx1;
    cz1 = cz1 > hf->nz - 2 ? hf->nz - 2 : cz1;
    if (cx1 < cx0 || cz1 < cz0)
    {
        return; // fully off the grid
    }
    m3HfCells range = {cx0, cx1, cz0, cz1};
    MeshPair pair = {&xfHv, hfShape, otherShape, hfIsA};
    m3MeshProbe probe = m3MakeMeshProbe(world, &xfHv, otherShape);
    if (cx1 - cx0 >= M3_HF_WINDOW || cz1 - cz0 >= M3_HF_WINDOW)
    {
        WeldWindows(world, fresh, &pair, &probe, range);
        return;
    }
    // One window: a list, or a dense pass where that is too short. The
    // whole range is its own, so its cells need no telling apart.
    WeldWindow(world, fresh, &pair, &probe, range);
}

// Voxel chunk versus convex: the surface BVH gathers merged
// boxes in ascending order; each candidate runs the family's exact
// kernel in the CHUNK frame (boxes are axis-aligned there by
// construction, so the sphere case is an exact clamp); the deepest
// candidate wins the manifold (ties to the lower box index via the
// ascending scan). Cross-box point merging and seam welding are not
// done; a flat floor merges into one box, so resting contacts
// get full manifolds today. Feature ids mix the box index so warm
// starts follow their box across rebuilds.
void m3CollideVoxelConvex(m3World* world, m3Manifold* fresh, int32_t voxelShape, int32_t otherShape,
                          int voxelIsA)
{
    int32_t slot = world->shapes.shapeVoxelIndex[voxelShape];
    const m3VoxelChunkData* chunk = &world->voxels.voxelData[slot];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = chunk->cellSize;
    int32_t voxelBody = world->shapes.shapeBody[voxelShape];
    int32_t otherBody = world->shapes.shapeBody[otherShape];
    m3Transform xfVv = m3ShapeWorldTransform(world, voxelShape);
    m3Transform xfOv = m3ShapeWorldTransform(world, otherShape);
    const m3Transform* xfV = &xfVv;
    const m3Transform* xfO = &xfOv;
    uint8_t otherType = world->shapes.shapeType[otherShape];

    m3Quat conjV = {-xfV->q.x, -xfV->q.y, -xfV->q.z, xfV->q.w};
    m3Quat qRel = m3MulQuat(conjV, xfO->q);
    m3Vec3 dp = {(float)(xfO->p.x - xfV->p.x), (float)(xfO->p.y - xfV->p.y),
                 (float)(xfO->p.z - xfV->p.z)};
    m3Vec3 pRel = m3InvRotateVec3(xfV->q, dp);

    float radius = world->shapes.shapeGeom[otherShape].s;
    m3Vec3 s1 = {0.0f, 0.0f, 0.0f};
    m3Vec3 s2 = {0.0f, 0.0f, 0.0f};
    m3Vec3 boundLo;
    m3Vec3 boundHi;
    m3HullData otherHullLocal;
    const m3HullData* otherHull = NULL;
    if (otherType == (uint8_t)m3_hullShape)
    {
        otherHull = &world->hulls.hullData[world->shapes.shapeHullIndex[otherShape]];
        boundLo = (m3Vec3){3.4e38f, 3.4e38f, 3.4e38f};
        boundHi = (m3Vec3){-3.4e38f, -3.4e38f, -3.4e38f};
        for (int32_t v = 0; v < otherHull->vertexCount; ++v)
        {
            m3Vec3 p = m3Add3(m3RotateVec3(qRel, otherHull->vertices[v]), pRel);
            boundLo.x = m3MinF(boundLo.x, p.x);
            boundLo.y = m3MinF(boundLo.y, p.y);
            boundLo.z = m3MinF(boundLo.z, p.z);
            boundHi.x = m3MaxF(boundHi.x, p.x);
            boundHi.y = m3MaxF(boundHi.y, p.y);
            boundHi.z = m3MaxF(boundHi.z, p.z);
        }
        radius = 0.0f;
        (void)otherHullLocal;
    }
    else if (otherType == (uint8_t)m3_sphereShape)
    {
        s1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        boundLo = s1;
        boundHi = s1;
    }
    else
    {
        s1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v), pRel);
        s2 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[otherShape].v2), pRel);
        boundLo.x = m3MinF(s1.x, s2.x);
        boundLo.y = m3MinF(s1.y, s2.y);
        boundLo.z = m3MinF(s1.z, s2.z);
        boundHi.x = m3MaxF(s1.x, s2.x);
        boundHi.y = m3MaxF(s1.y, s2.y);
        boundHi.z = m3MaxF(s1.z, s2.z);
    }
    float reach = radius + M3_SPECULATIVE_DISTANCE;

    // Interior depenetration: when the OTHER shape's center
    // is inside the solid, the surface candidates are meaningless
    // (every nearby face is interior). A grid BFS names the nearest
    // exposed face; one synthetic contact walks the body out at a
    // depth clamped to two cells per step, so the soft solver's
    // pushout stays gentle by construction: recovery, never launch.
    {
        m3Vec3 center;
        if (otherType == (uint8_t)m3_hullShape)
        {
            center = m3Add3(m3RotateVec3(qRel, otherHull->unitCom), pRel);
        }
        else if (otherType == (uint8_t)m3_sphereShape)
        {
            center = s1;
        }
        else
        {
            center = m3MulSV3(0.5f, m3Add3(s1, s2));
        }
        m3Vec3 escapeNormal;
        float escapePlane;
        if (m3VoxelEscape(world, slot, center, &escapeNormal, &escapePlane))
        {
            float along = m3Dot3(escapeNormal, center);
            float plane = escapePlane *
                          (escapeNormal.x + escapeNormal.y + escapeNormal.z > 0.0f ? 1.0f : -1.0f);
            float depth = plane - along; // distance from center to the
                                         // exit plane along the normal
            float maxStep = 2.0f * cell;
            depth = m3MinF(depth, maxStep);
            m3Manifold escape;
            memset(&escape, 0, sizeof(escape));
            escape.normal = escapeNormal;
            escape.pointCount = 1;
            escape.points[0].anchorA = m3Add3(center, m3MulSV3(depth, escapeNormal));
            escape.points[0].anchorB = center;
            escape.points[0].separation = -(depth + radius);
            escape.points[0].id = 0x7FFE; // the reserved escape feature
            fresh->normal = m3RotateVec3(xfV->q, escape.normal);
            fresh->pointCount = 1;
            m3Vec3 rA = m3RotateVec3(xfV->q, escape.points[0].anchorA);
            m3Vec3 rB = m3RotateVec3(xfV->q, escape.points[0].anchorB);
            fresh->points[0] = escape.points[0];
            fresh->points[0].anchorA =
                m3AnchorFromCom(world, voxelBody, xfV->p.x + (double)rA.x, xfV->p.y + (double)rA.y,
                                xfV->p.z + (double)rA.z);
            fresh->points[0].anchorB =
                m3AnchorFromCom(world, otherBody, xfV->p.x + (double)rB.x, xfV->p.y + (double)rB.y,
                                xfV->p.z + (double)rB.z);
            if (!voxelIsA)
            {
                fresh->normal = m3Neg3(fresh->normal);
                m3Vec3 tmp = fresh->points[0].anchorA;
                fresh->points[0].anchorA = fresh->points[0].anchorB;
                fresh->points[0].anchorB = tmp;
            }
            return;
        }
    }

    m3MeshBvhHits gather;
    m3Vec3 qlo = {boundLo.x - reach, boundLo.y - reach, boundLo.z - reach};
    m3Vec3 qhi = {boundHi.x + reach, boundHi.y + reach, boundHi.z + reach};
    m3MeshBvhGather(&surface->bvh, qlo, qhi, &gather);

    m3Manifold best;
    memset(&best, 0, sizeof(best));
    float bestScore = 3.4e38f;
    for (int32_t box = m3MeshBvhFirstHit(&gather); box >= 0; box = m3MeshBvhNextHit(&gather, box))
    {
        m3Manifold local;
        memset(&local, 0, sizeof(local));
        // Seam welding: a covered face is interior geometry.
        // Extending it one chunk length outward models the solid
        // continuing through the seam, so the clamp and the SATs can
        // only ever answer with exposed features. No ghost normals.
        m3Vec3 boxLo;
        m3Vec3 boxHi;
        m3VoxelBoxBounds(surface, cell, box, &boxLo, &boxHi);
        {
            float ext = (float)M3_VOXEL_DIM * cell;
            uint8_t covered = surface->boxCovered[box];
            if ((covered & 1u) != 0)
            {
                boxLo.x -= ext;
            }
            if ((covered & 2u) != 0)
            {
                boxHi.x += ext;
            }
            if ((covered & 4u) != 0)
            {
                boxLo.y -= ext;
            }
            if ((covered & 8u) != 0)
            {
                boxHi.y += ext;
            }
            if ((covered & 16u) != 0)
            {
                boxLo.z -= ext;
            }
            if ((covered & 32u) != 0)
            {
                boxHi.z += ext;
            }
        }
        if (otherType == (uint8_t)m3_sphereShape)
        {
            m3Vec3 lo = boxLo;
            m3Vec3 hi = boxHi;
            m3Vec3 closest = {m3ClampF(s1.x, lo.x, hi.x), m3ClampF(s1.y, lo.y, hi.y),
                              m3ClampF(s1.z, lo.z, hi.z)};
            m3Vec3 d = m3Sub3(s1, closest);
            float d2 = m3Dot3(d, d);
            if (d2 > 0.0f)
            {
                float dist = sqrtf(d2);
                float sep = dist - radius;
                if (sep <= M3_SPECULATIVE_DISTANCE)
                {
                    m3Vec3 n = m3MulSV3(1.0f / dist, d);
                    local.normal = n;
                    local.pointCount = 1;
                    local.points[0].anchorA = closest;
                    local.points[0].anchorB = m3Sub3(s1, m3MulSV3(radius, n));
                    local.points[0].separation = sep;
                    local.points[0].id = 0;
                }
            }
            else
            {
                // Center inside the box: the least-deep face is the
                // exact minimum translation (axis-aligned, so it is
                // a six-way comparison, not an iteration).
                float depth[6] = {s1.x - lo.x, hi.x - s1.x, s1.y - lo.y,
                                  hi.y - s1.y, s1.z - lo.z, hi.z - s1.z};
                int32_t face = 0;
                for (int32_t k = 1; k < 6; ++k)
                {
                    if (depth[k] < depth[face])
                    {
                        face = k;
                    }
                }
                static const m3Vec3 outward[6] = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f},
                                                  {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
                                                  {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 1.0f}};
                m3Vec3 n = outward[face];
                local.normal = n;
                local.pointCount = 1;
                local.points[0].anchorA = m3Add3(s1, m3MulSV3(depth[face], n));
                local.points[0].anchorB = m3Sub3(s1, m3MulSV3(radius, n));
                local.points[0].separation = -depth[face] - radius;
                local.points[0].id = 0;
            }
        }
        else
        {
            m3HullData boxHull;
            m3VoxelBoundsHull(boxLo, boxHi, &boxHull);
            if (otherType == (uint8_t)m3_capsuleShape)
            {
                local = m3CollideSegmentHull(&boxHull, s1, s2, radius);
            }
            else
            {
                local = m3CollideHulls(&boxHull, otherHull, qRel, pRel);
            }
        }
        if (local.pointCount == 0)
        {
            continue;
        }
        float score = 3.4e38f;
        for (int32_t k = 0; k < local.pointCount; ++k)
        {
            score = m3MinF(score, local.points[k].separation);
            // Mix the box index into the feature id so a warm start
            // follows its box, never a neighbor's.
            local.points[k].id = (uint16_t)(local.points[k].id ^ (uint16_t)(box * 0x9E3u));
        }
        if (score < bestScore)
        {
            bestScore = score;
            best = local;
        }
    }

    if (best.pointCount == 0)
    {
        return;
    }
    // Rebase from the chunk frame to world COM anchors (the hull-hull
    // convention: anchors arrive as chunk-frame positions).
    fresh->normal = m3RotateVec3(xfV->q, best.normal);
    fresh->pointCount = best.pointCount;
    for (int32_t k = 0; k < best.pointCount; ++k)
    {
        m3Vec3 rA = m3RotateVec3(xfV->q, best.points[k].anchorA);
        m3Vec3 rB = m3RotateVec3(xfV->q, best.points[k].anchorB);
        fresh->points[k] = best.points[k];
        fresh->points[k].anchorA =
            m3AnchorFromCom(world, voxelBody, xfV->p.x + (double)rA.x, xfV->p.y + (double)rA.y,
                            xfV->p.z + (double)rA.z);
        fresh->points[k].anchorB =
            m3AnchorFromCom(world, otherBody, xfV->p.x + (double)rB.x, xfV->p.y + (double)rB.y,
                            xfV->p.z + (double)rB.z);
    }
    if (!voxelIsA)
    {
        fresh->normal = m3Neg3(fresh->normal);
        for (int32_t k = 0; k < fresh->pointCount; ++k)
        {
            m3Vec3 tmp = fresh->points[k].anchorA;
            fresh->points[k].anchorA = fresh->points[k].anchorB;
            fresh->points[k].anchorB = tmp;
        }
    }
}
