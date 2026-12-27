// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Lattice-to-lattice work in the soft pass: particle contacts between
// different soft bodies and the soft-to-soft pins. Both run once per
// substep in canonical order (lower slot first, ascending particles) and
// keep no state of their own: contacts are transient projections. An
// anchored particle stands for its body, which takes the push.

#include "softbody.h"
#include "softbody_cull.h"
#include "softbody_hold.h"
#include "world_internal.h"

#include <math.h>

static m3Vec3 PosDelta(const m3Pos3* a, const m3Pos3* b)
{
    return (m3Vec3){(float)(a->x - b->x), (float)(a->y - b->y), (float)(a->z - b->z)};
}

// The bounds of a lattice's predicted positions.
static void LatticeBounds(const m3World* world, int32_t slot, double lo[3], double hi[3])
{
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    lo[0] = lo[1] = lo[2] = 1.0e30;
    hi[0] = hi[1] = hi[2] = -1.0e30;
    for (int32_t i = 0; i < world->softBodies.softParticleCount[slot]; ++i)
    {
        const m3Pos3* p = &world->softBodies.softPos[base + i];
        lo[0] = p->x < lo[0] ? p->x : lo[0];
        lo[1] = p->y < lo[1] ? p->y : lo[1];
        lo[2] = p->z < lo[2] ? p->z : lo[2];
        hi[0] = p->x > hi[0] ? p->x : hi[0];
        hi[1] = p->y > hi[1] ? p->y : hi[1];
        hi[2] = p->z > hi[2] ? p->z : hi[2];
    }
}

// Particle i of one soft body and j of another.
typedef struct PairOf
{
    m3World* world;
    const m3SoftStep* step;
    int32_t slots[2];
    float target; // how far apart they are at least
    bool again;   // they have met before in this substep
} PairOf;

// Moves the two ends by a way from each other, as light as each is along it.
static void SplitWay(const PairOf* pair, const m3SoftEnd ends[2], m3Vec3 way, m3Vec3 along)
{
    float gives[2] = {m3EndGives(pair->world, &ends[0], along),
                      m3EndGives(pair->world, &ends[1], along)};
    float all = gives[0] + gives[1];
    if (all > 0.0f)
    {
        m3MoveEnd(pair->world, pair->step, &ends[0], way, gives[0], all);
        m3MoveEnd(pair->world, pair->step, &ends[1], m3Neg3(way), gives[1], all);
    }
}

// Two ends on one body stay as far apart as they are.
M3_NODISCARD static bool OnOneBody(const m3SoftEnd ends[2])
{
    return ends[0].body >= 0 && ends[0].body == ends[1].body;
}

// Whether a join holds the two particles together. Pushed apart by both radii first,
// they would rub on each other in every substep: a jelly of 54 N joined to a
// particle on a platform pulled the platform about by over 100 N.
M3_NODISCARD static bool AreJoined(const PairOf* pair, int32_t i, int32_t j)
{
    const m3SoftBodies* sb = &pair->world->softBodies;
    int32_t first = pair->slots[0] * M3_MAX_SOFTBODY_ANCHORS;
    bool joined = false;
    for (int32_t k = first; k < first + sb->softSoftCount[pair->slots[0]] && !joined; ++k)
    {
        joined = sb->softSoftParticleA[k] == i && sb->softSoftParticleB[k] == j &&
                 sb->softSoftSlotB[k] == pair->slots[1] &&
                 sb->softSoftGenB[k] == sb->softPool.generations[pair->slots[1]];
    }
    return joined;
}

// Pushes two overlapping particles apart, split by inverse mass, then
// applies PBD friction with a fixed mix: the tangential motion of this
// substep shrinks by mu times the correction. Dead-centered pairs have
// no deterministic normal and skip.
static void ProjectParticlePair(const PairOf* pair, int32_t i, int32_t j)
{
    m3SoftBodies* sb = &pair->world->softBodies;
    int32_t ka = pair->slots[0] * M3_MAX_SOFTBODY_PARTICLES + i;
    int32_t kb = pair->slots[1] * M3_MAX_SOFTBODY_PARTICLES + j;
    if (AreJoined(pair, i, j))
    {
        return;
    }
    const m3SoftEnd ends[2] = {m3TakeEnd(pair->world, pair->slots[0], i),
                               m3TakeEnd(pair->world, pair->slots[1], j)};
    m3Vec3 d = PosDelta(&sb->softPos[ka], &sb->softPos[kb]);
    float dist2 = m3Dot3(d, d);
    if (dist2 >= pair->target * pair->target || dist2 <= 1.0e-12f || OnOneBody(ends))
    {
        return;
    }
    if (!pair->again && (ends[0].body >= 0 || ends[1].body >= 0))
    {
        m3NoteMeet(pair->step, (m3SoftMeet){ka, -1, kb});
    }
    float dist = sqrtf(dist2);
    m3Vec3 n = m3MulSV3(1.0f / dist, d);
    float pen = pair->target - dist;
    SplitWay(pair, ends, m3MulSV3(pen, n), n);
    const float mu = 0.5f;
    m3Vec3 velA = PosDelta(&sb->softPos[ka], &sb->softPrev[ka]);
    m3Vec3 velB = PosDelta(&sb->softPos[kb], &sb->softPrev[kb]);
    m3Vec3 rel = m3Sub3(velA, velB);
    m3Vec3 tangential = m3Sub3(rel, m3MulSV3(m3Dot3(rel, n), n));
    float tLen = m3Length3(tangential);
    if (tLen > 1.0e-9f)
    {
        float budget = mu * pen;
        float cut = tLen < budget ? tLen : budget;
        m3Vec3 along = m3MulSV3(1.0f / tLen, tangential);
        SplitWay(pair, ends, m3MulSV3(-cut, along), along);
    }
}

void m3SoftPairAgain(m3World* world, const m3SoftStep* step, int32_t ka, int32_t kb)
{
    int32_t a = ka / M3_MAX_SOFTBODY_PARTICLES;
    int32_t b = kb / M3_MAX_SOFTBODY_PARTICLES;
    const PairOf pair = {world,
                         step,
                         {a, b},
                         world->softBodies.softRadius[a] + world->softBodies.softRadius[b],
                         true};
    ProjectParticlePair(&pair, ka % M3_MAX_SOFTBODY_PARTICLES, kb % M3_MAX_SOFTBODY_PARTICLES);
}

// Whether a particle is too far from a box to touch what lies in it.
M3_NODISCARD static bool IsClear(const m3Pos3* p, const double lo[3], const double hi[3],
                                 double reach)
{
    return p->x > hi[0] + reach || p->x < lo[0] - reach || p->y > hi[1] + reach ||
           p->y < lo[1] - reach || p->z > hi[2] + reach || p->z < lo[2] - reach;
}

// All particles of one soft body against all of another, which lies in [lo, hi].
static void CollidePair(const PairOf* pair, double lo[3], double hi[3])
{
    const m3SoftBodies* sb = &pair->world->softBodies;
    const m3Pos3* atA = &sb->softPos[pair->slots[0] * M3_MAX_SOFTBODY_PARTICLES];
    const m3Pos3* atB = &sb->softPos[pair->slots[1] * M3_MAX_SOFTBODY_PARTICLES];
    const int32_t count = sb->softParticleCount[pair->slots[1]];
    const float target = pair->target;
    for (int32_t i = 0; i < sb->softParticleCount[pair->slots[0]]; ++i)
    {
        if (sb->softCullOff == 0 && IsClear(&atA[i], lo, hi, (double)target))
        {
            continue;
        }
        for (int32_t j = 0; j < count; ++j)
        {
            m3Vec3 d = PosDelta(&atA[i], &atB[j]);
            if (m3Dot3(d, d) < target * target)
            {
                ProjectParticlePair(pair, i, j);
                m3SoftGrowBox(lo, hi, atB[j]);
            }
        }
    }
}

// Particle pairs between different lattices. Self-collision stays out
// on purpose: a box lattice's structure rods hold it apart at these
// scales.
void m3SoftSoftContacts(m3World* world, const m3SoftStep* step)
{
    m3SoftBodies* sb = &world->softBodies;
    m3PlaceAnchored(world);
    for (int32_t a = 0; a < sb->softPool.maxIndex; ++a)
    {
        if (sb->softPool.alive[a] == 0)
        {
            continue;
        }
        double loA[3];
        double hiA[3];
        LatticeBounds(world, a, loA, hiA);
        for (int32_t b = a + 1; b < sb->softPool.maxIndex; ++b)
        {
            if (sb->softPool.alive[b] == 0)
            {
                continue;
            }
            float target = sb->softRadius[a] + sb->softRadius[b];
            double reach = (double)target;
            double loB[3];
            double hiB[3];
            LatticeBounds(world, b, loB, hiB);
            if (loA[0] > hiB[0] + reach || loB[0] > hiA[0] + reach || loA[1] > hiB[1] + reach ||
                loB[1] > hiA[1] + reach || loA[2] > hiB[2] + reach || loB[2] > hiA[2] + reach)
            {
                continue; // lattices out of reach
            }
            const PairOf pair = {world, step, {a, b}, target, false};
            CollidePair(&pair, loB, hiB);
        }
    }
}

// Position equality between two lattices' particles, split by inverse
// mass; the lower slot owns the pin. Either side dying releases it.
void m3SoftSoftAnchors(m3World* world, const m3SoftStep* step)
{
    m3SoftBodies* sb = &world->softBodies;
    for (int32_t sa = 0; sa < sb->softPool.maxIndex; ++sa)
    {
        for (int32_t a = 0; sb->softPool.alive[sa] != 0 && a < sb->softSoftCount[sa]; ++a)
        {
            int32_t ak = sa * M3_MAX_SOFTBODY_ANCHORS + a;
            int32_t other = sb->softSoftSlotB[ak];
            if (other < 0 || sb->softPool.alive[other] == 0 ||
                sb->softPool.generations[other] != sb->softSoftGenB[ak])
            {
                continue;
            }
            // The anchor call checks both particles against their bodies'
            // counts, and restore refuses one that is not below it.
            M3_ASSERT(sb->softSoftParticleA[ak] >= 0 &&
                      sb->softSoftParticleA[ak] < sb->softParticleCount[sa] &&
                      sb->softSoftParticleB[ak] >= 0 &&
                      sb->softSoftParticleB[ak] < sb->softParticleCount[other]);
            const PairOf pair = {world, step, {sa, other}, 0.0f, false};
            const m3SoftEnd ends[2] = {m3TakeEnd(world, sa, sb->softSoftParticleA[ak]),
                                       m3TakeEnd(world, other, sb->softSoftParticleB[ak])};
            m3Vec3 d = PosDelta(&sb->softPos[ends[1].particle], &sb->softPos[ends[0].particle]);
            float len = m3Length3(d);
            if (len > 1.0e-9f && !OnOneBody(ends))
            {
                SplitWay(&pair, ends, d, m3MulSV3(1.0f / len, d));
            }
        }
    }
}
