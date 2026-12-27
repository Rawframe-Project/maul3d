// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Welding without a list (mesh_dense.h). Nothing is kept for a triangle
// but bits, so any number of them takes part. The rules are those of
// WeldTriangles in manifold_mesh.c with two changes that keep the time
// even for each triangle. A hull's waiting contacts make no claims among
// themselves, and an edge counts as claimed when both its corners are. Of
// a round shape's waiting contacts only the nearest counts, where the list
// has every nearer one claim before the next: on flat ground each further
// triangle would else hold the shape at a point beside its bottom.
//
// Altered from Box3D's mesh_contact.c.
// Theirs: the claims, as in manifold_mesh.c here.
// Ours: all else.
// Their license is in LICENSES/MIT-box3d.txt.

#include "mesh_dense.h"

#include "manifold.h"

#include <float.h>
#include <string.h>

#define VOTES 16

typedef struct Lists
{
    uint64_t* trusted;  // bits by triangle
    uint64_t* waiting;  // bits by triangle
    uint64_t* vertices; // bits by vertex: the trusted triangles' own
    int32_t triangleWords;
    m3Vec3 votes[VOTES]; // normals of the contacts with a say, or that agree
    bool voteSays[VOTES];
    int32_t voteCount;
} Lists;

static void SetBit(uint64_t* bits, int32_t k)
{
    bits[k >> 6] |= (uint64_t)1 << (k & 63);
}

static void ClearBit(uint64_t* bits, int32_t k)
{
    bits[k >> 6] &= ~((uint64_t)1 << (k & 63));
}

M3_NODISCARD static bool HasBit(const uint64_t* bits, int32_t k)
{
    return (bits[k >> 6] >> (k & 63) & 1u) != 0;
}

// The first set bit at or above k, or -1.
static int32_t NextBit(const uint64_t* bits, int32_t words, int32_t k)
{
    for (int32_t w = k >> 6; w < words; ++w)
    {
        uint64_t rest = w == k >> 6 ? bits[w] & (~(uint64_t)0 << (k & 63)) : bits[w];
        if (rest != 0)
        {
            return (w << 6) + __builtin_ctzll(rest);
        }
    }
    return -1;
}

void m3DenseBegin(m3DenseManifold* dense, float reach)
{
    memset(dense, 0, sizeof(*dense));
    dense->reach = reach;
    memset(dense->key, 0xFF, sizeof(dense->key));
}

static void SeeAlong(m3DenseManifold* dense, m3Vec3 normal)
{
    dense->seen = normal;
    m3MakeTangentBasis(normal, &dense->t1, &dense->t2);
}

// The higher score has a place, the lower key on ties.
static void OfferPoint(m3DenseManifold* dense, int32_t place, float score,
                       const m3TriManifold* local, int32_t p, int32_t key, uint16_t material)
{
    if (dense->key[place] < 0 || score > dense->score[place] ||
        (score == dense->score[place] && key < dense->key[place]))
    {
        dense->key[place] = key;
        dense->score[place] = score;
        dense->point[place] = local->point[p];
        dense->sep[place] = local->separation[p];
        dense->material[place] = material;
    }
}

// The deepest contact of all gives the manifold its normal. The points are
// taken for the first one, which on even ground is the last one's but for
// rounding.
static void OfferNormal(m3DenseManifold* dense, const m3TriManifold* local, int32_t key)
{
    for (int32_t p = 0; p < local->pointCount; ++p)
    {
        float sep = local->separation[p];
        if (dense->found &&
            (sep > dense->deepest || (sep == dense->deepest && key >= dense->deepestKey)))
        {
            continue;
        }
        if (!dense->found)
        {
            SeeAlong(dense, local->normal);
        }
        dense->found = true;
        dense->deepest = sep;
        dense->deepestKey = key;
        dense->normal = local->normal;
    }
}

// The contact's lowest separation.
static float Deepest(const m3TriManifold* local)
{
    float deepest = FLT_MAX;
    for (int32_t p = 0; p < local->pointCount; ++p)
    {
        deepest = m3MinF(deepest, local->separation[p]);
    }
    return deepest;
}

// Takes one accepted contact in.
static void OfferContact(m3DenseManifold* dense, const m3TriManifold* local, int32_t key,
                         uint16_t material)
{
    if (key < 0)
    {
        return; // another pair's, or another window's
    }
    for (int32_t k = 0; k < dense->takenCount; ++k)
    {
        if (m3Dot3(local->normal, dense->taken[k]) >= M3_ONE_WAY)
        {
            return;
        }
    }
    if (!dense->settled)
    {
        OfferNormal(dense, local, key);
    }
    if (m3Dot3(local->normal, dense->seen) < M3_ONE_WAY)
    {
        dense->beside = dense->beside || Deepest(local) <= dense->reach;
        return;
    }
    for (int32_t p = 0; p < local->pointCount; ++p)
    {
        int32_t pointKey = key << 2 | local->localId[p];
        float x = m3Dot3(local->point[p], dense->t1);
        float y = m3Dot3(local->point[p], dense->t2);
        OfferPoint(dense, M3_DENSE_WAYS, -local->separation[p], local, p, pointKey, material);
        float a = 0.707106781f * (x + y);
        float b = 0.707106781f * (x - y);
        const float out[M3_DENSE_WAYS] = {x, a, y, -b, -x, -a, -y, b};
        for (int32_t k = 0; k < M3_DENSE_WAYS; ++k)
        {
            if (out[k] >= dense->score[k] || dense->key[k] < 0)
            {
                OfferPoint(dense, k, out[k], local, p, pointKey, material);
            }
        }
    }
}

// Keeps the nearest. Of equals the pair's own contact comes first, so one
// of the two pairs at a border always holds it, then the lower key.
static void OfferNearest(m3DenseNearest* nearest, const m3DenseNearest* next)
{
    bool nearer = !nearest->found || next->sep < nearest->sep;
    bool even = nearest->found && next->sep == nearest->sep;
    if (nearer ||
        (even && (next->ghost != nearest->ghost ? nearest->ghost : next->key < nearest->key)))
    {
        *nearest = *next;
    }
}

bool m3DenseAgain(m3DenseManifold* dense)
{
    for (int32_t part = 0; part < M3_PROBE_PARTS; ++part)
    {
        const m3DenseNearest* nearest = &dense->nearest[part];
        if (nearest->found && !nearest->ghost && !nearest->trusted)
        {
            OfferContact(dense, &nearest->local, nearest->key, nearest->material);
        }
    }
    // A quarter of a degree moves no corner of the patch.
    bool again = dense->found && !dense->settled && m3Dot3(dense->seen, dense->normal) < 0.99999f;
    if (again)
    {
        dense->settled = true;
        SeeAlong(dense, dense->normal);
        dense->beside = false;
        memset(dense->key, 0xFF, sizeof(dense->key));
    }
    return again;
}

bool m3DenseNext(m3DenseManifold* dense)
{
    if (!dense->beside || dense->takenCount == M3_MAX_FURTHER)
    {
        return false;
    }
    m3DenseManifold next;
    m3DenseBegin(&next, dense->reach);
    memcpy(next.taken, dense->taken, sizeof(next.taken));
    next.taken[dense->takenCount] = dense->normal;
    next.takenCount = dense->takenCount + 1;
    *dense = next;
    return true;
}

// The key of triangle t: its index in a mesh, or its place in the height
// field, which stays when the window moves. -1 when another pair or window
// answers for it.
static int32_t KeyOf(const m3DenseSurface* surface, int32_t t)
{
    if (t >= surface->ghosts->own)
    {
        return -1;
    }
    if (surface->hf == NULL)
    {
        return t;
    }
    // The window lays out its corners row by row; a triangle's lowest one
    // in x and in z is its cell's.
    const uint16_t* i = &surface->mesh->indices[3 * t];
    int32_t across = surface->first.x1 - surface->first.x0 + 2;
    int32_t x = M3_MAX_HEIGHTFIELD_SIZE;
    int32_t z = M3_MAX_HEIGHTFIELD_SIZE;
    int32_t sum = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        x = i[k] % across < x ? i[k] % across : x;
        z = i[k] / across < z ? i[k] / across : z;
        sum += i[k] / across;
    }
    int32_t half = sum - 3 * z - 1; // one corner on the far row, or two
    x += surface->first.x0;
    z += surface->first.z0;
    if (x < surface->own.x0 || x > surface->own.x1 || z < surface->own.z0 || z > surface->own.z1)
    {
        return -1;
    }
    return 2 * (z * (surface->hf->nx - 1) + x) + half;
}

static uint16_t MaterialOf(const m3DenseSurface* surface, int32_t t)
{
    const m3MeshData* mesh = surface->mesh;
    return mesh->materialCount > 0 ? (uint16_t)(mesh->triMaterials[t] << 12) : 0;
}

// Whether a trusted ghost has the edge from a to b.
M3_NODISCARD static bool EdgeHeldByGhost(const m3DenseSurface* surface, const Lists* lists,
                                         uint16_t a, uint16_t b)
{
    if (!HasBit(lists->vertices, a) || !HasBit(lists->vertices, b))
    {
        return false;
    }
    for (int32_t t = NextBit(lists->trusted, lists->triangleWords, surface->ghosts->own); t >= 0;
         t = NextBit(lists->trusted, lists->triangleWords, t + 1))
    {
        const uint16_t* g = &surface->mesh->indices[3 * t];
        if ((g[0] == a || g[1] == a || g[2] == a) && (g[0] == b || g[1] == b || g[2] == b))
        {
            return true;
        }
    }
    return false;
}

// The triangle's convex edges, less those the ground goes on through in a
// field beside this one.
static uint8_t ConvexEdges(const m3DenseSurface* surface, const Lists* lists, int32_t t,
                           const m3TriManifold* local)
{
    uint8_t convex = surface->mesh->edgeFlags[t];
    int32_t own = surface->ghosts->own;
    if (own == surface->mesh->triangleCount || t >= own ||
        local->feature == M3_TRI_FEATURE_HULL_FACE)
    {
        return convex;
    }
    const uint16_t* v = &surface->mesh->indices[3 * t];
    for (int32_t k = 0; k < 3; ++k)
    {
        uint16_t a = v[k];
        uint16_t b = v[(k + 1) % 3];
        bool held = EdgeHeldByGhost(surface, lists, a, b);
        convex &= held ? (uint8_t)~(1 << k) : (uint8_t)0xFF;
    }
    return convex;
}

// Whether a hull's waiting contact stands: the rule of
// m3WaitingContactSurvives.
M3_NODISCARD static bool WaitingStands(const m3DenseSurface* surface, const Lists* lists, int32_t t,
                                       const m3TriManifold* local)
{
    const uint16_t* v = &surface->mesh->indices[3 * t];
    int32_t fresh = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        bool from = HasBit(lists->vertices, v[k]);
        bool to = HasBit(lists->vertices, v[(k + 1) % 3]);
        fresh |= from && to ? 0 : 1 << k;
        fresh |= from ? 0 : 8 << k;
    }
    return m3WaitingContactSurvives(local->feature, ConvexEdges(surface, lists, t, local), fresh);
}

// Remembers an accepted contact's normal for the contacts beside the shape;
// one close to a normal already known adds nothing.
static void Vote(Lists* lists, const m3TriManifold* local)
{
    bool says = m3MeshContactHasSay(local);
    for (int32_t k = 0; k < lists->voteCount; ++k)
    {
        if (lists->voteSays[k] == says && m3Dot3(lists->votes[k], local->normal) > 0.95f)
        {
            return;
        }
    }
    if (lists->voteCount < VOTES)
    {
        lists->votes[lists->voteCount] = local->normal;
        lists->voteSays[lists->voteCount++] = says;
    }
}

// As BesideStands in manifold_mesh.c, against the normals remembered.
M3_NODISCARD static bool BesideStands(const Lists* lists, const m3TriManifold* local)
{
    bool against = false;
    for (int32_t k = 0; k < lists->voteCount; ++k)
    {
        if (m3Dot3(lists->votes[k], local->normal) > 0.5f)
        {
            return true;
        }
        against = against || lists->voteSays[k];
    }
    return !against;
}

// The trusted contacts, which claim their features and count at once. The
// others are listed.
static void AddTrusted(m3DenseManifold* dense, const m3DenseSurface* surface, Lists* lists)
{
    const m3MeshData* mesh = surface->mesh;
    int32_t t = surface->gather != NULL ? m3MeshBvhFirstHit(surface->gather) : 0;
    while (t >= 0 && t < mesh->triangleCount)
    {
        m3MeshCandidate cand;
        if (m3MakeMeshCandidate(mesh, surface->ghosts, surface->probe, t, &cand))
        {
            if (m3TrustedMeshContact(&cand.local))
            {
                SetBit(lists->trusted, t);
                for (int32_t k = 0; k < 3; ++k)
                {
                    SetBit(lists->vertices, mesh->indices[3 * t + k]);
                }
                Vote(lists, &cand.local);
                OfferContact(dense, &cand.local, KeyOf(surface, t), MaterialOf(surface, t));
            }
            else
            {
                SetBit(lists->waiting, t);
            }
        }
        t = surface->gather != NULL ? m3MeshBvhNextHit(surface->gather, t) : t + 1;
    }
}

// The listed contacts. Those beside the shape stay on the list and come
// last, when every other one is known.
static void AddWaiting(m3DenseManifold* dense, const m3DenseSurface* surface, Lists* lists)
{
    int32_t words = lists->triangleWords;
    for (int32_t last = 0; last < 2; ++last)
    {
        for (int32_t t = NextBit(lists->waiting, words, 0); t >= 0;
             t = NextBit(lists->waiting, words, t + 1))
        {
            m3MeshCandidate cand;
            const m3TriManifold* local = &cand.local;
            if (!m3MakeMeshCandidate(surface->mesh, surface->ghosts, surface->probe, t, &cand) ||
                (last == 0 && local->feature == M3_TRI_FEATURE_BESIDE))
            {
                continue;
            }
            bool stands =
                last == 0 ? WaitingStands(surface, lists, t, local) : BesideStands(lists, local);
            if (last == 0)
            {
                ClearBit(lists->waiting, t);
            }
            if (stands && last == 0)
            {
                Vote(lists, local);
            }
            if (stands)
            {
                OfferContact(dense, local, KeyOf(surface, t), MaterialOf(surface, t));
            }
        }
    }
}

// Takes in one contact of a round shape's part. Face contacts count at
// once, the others compete for the nearest.
static void OfferRound(m3DenseManifold* dense, m3ProbePart part, const m3TriManifold* local,
                       m3DenseNearest* next)
{
    next->local = *local;
    next->trusted = m3TrustedMeshContact(local);
    next->sep = Deepest(local);
    if (part != M3_PROBE_WHOLE)
    {
        // A name of its own beside the whole shape's two points.
        next->local.localId[0] = (uint16_t)(part + 1);
    }
    else if (next->trusted)
    {
        OfferContact(dense, local, next->key, next->material);
    }
    if (!dense->settled)
    {
        OfferNearest(&dense->nearest[part], next);
    }
}

// A round shape's contacts. Another window answers for the triangles of its
// own cells.
static void AddRound(m3DenseManifold* dense, const m3DenseSurface* surface)
{
    const m3MeshData* mesh = surface->mesh;
    int32_t parts = surface->probe->type == (uint8_t)m3_capsuleShape ? M3_PROBE_PARTS : 1;
    int32_t t = surface->gather != NULL ? m3MeshBvhFirstHit(surface->gather) : 0;
    while (t >= 0 && t < mesh->triangleCount)
    {
        m3DenseNearest next = {.found = true, .ghost = t >= surface->ghosts->own};
        next.key = KeyOf(surface, t);
        next.material = next.key < 0 ? 0 : MaterialOf(surface, t);
        int32_t asked = next.key >= 0 || next.ghost ? parts : 0;
        m3MeshCandidate cand;
        for (int32_t part = 0; part < asked; ++part)
        {
            if (m3MakePartCandidate(mesh, surface->ghosts, surface->probe, (m3ProbePart)part, t,
                                    &cand))
            {
                OfferRound(dense, (m3ProbePart)part, &cand.local, &next);
            }
        }
        t = surface->gather != NULL ? m3MeshBvhNextHit(surface->gather, t) : t + 1;
    }
}

static void AddSurface(m3DenseManifold* dense, const m3DenseSurface* surface, uint64_t* words,
                       int32_t triangleWords)
{
    Lists lists;
    lists.trusted = words;
    lists.waiting = words + triangleWords;
    lists.vertices = words + 2 * triangleWords;
    lists.triangleWords = triangleWords;
    lists.voteCount = 0;
    AddTrusted(dense, surface, &lists);
    AddWaiting(dense, surface, &lists);
}

void m3DenseAddMesh(m3DenseManifold* dense, const m3DenseSurface* surface)
{
    if (surface->probe->hull == NULL)
    {
        AddRound(dense, surface);
        return;
    }
    enum
    {
        TRIANGLE_WORDS = (M3_MAX_MESH_TRIANGLES + 63) / 64,
        VERTEX_WORDS = (M3_MAX_MESH_VERTICES + 63) / 64
    };
    uint64_t words[2 * TRIANGLE_WORDS + VERTEX_WORDS];
    int32_t triangleWords = (surface->mesh->triangleCount + 63) / 64;
    int32_t vertexWords = (surface->mesh->vertexCount + 63) / 64;
    memset(words, 0, (size_t)(2 * triangleWords + vertexWords) * sizeof(uint64_t));
    AddSurface(dense, surface, words, triangleWords);
}

void m3DenseAddWindow(m3DenseManifold* dense, const m3DenseSurface* surface)
{
    if (surface->probe->hull == NULL)
    {
        AddRound(dense, surface);
        return;
    }
    enum
    {
        TRIANGLE_WORDS = (M3_HF_BUFFER_TRIANGLES + 63) / 64,
        VERTEX_WORDS = (M3_HF_BUFFER_CORNERS + 63) / 64
    };
    uint64_t words[2 * TRIANGLE_WORDS + VERTEX_WORDS] = {0};
    AddSurface(dense, surface, words, (surface->mesh->triangleCount + 63) / 64);
}

int32_t m3DensePoints(const m3DenseManifold* dense, m3Vec3 point[M3_DENSE_WAYS + 1],
                      float sep[M3_DENSE_WAYS + 1], uint16_t id[M3_DENSE_WAYS + 1],
                      uint16_t material[M3_DENSE_WAYS + 1])
{
    int32_t count = 0;
    int32_t taken = -1;
    for (;;)
    {
        int32_t next = -1;
        for (int32_t k = 0; k <= M3_DENSE_WAYS; ++k)
        {
            if (dense->key[k] > taken && (next < 0 || dense->key[k] < dense->key[next]))
            {
                next = k;
            }
        }
        if (next < 0)
        {
            return count;
        }
        taken = dense->key[next];
        point[count] = dense->point[next];
        sep[count] = dense->sep[next];
        id[count] = (uint16_t)taken;
        material[count++] = dense->material[next];
    }
}
