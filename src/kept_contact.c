// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Two hulls that lie on each other, or one on a plane, keep their contact for
// as long as they hardly move: the normal and the arms stay in the world as
// the last full test found them, and only the separations go on, as they do
// from substep to substep. A contact is a spring, and a column on springs
// buckles: arms made anew in each step move with the lean, the weight then
// presses further out on the side it leans to, and the column falls over by
// itself. It is the arms that hold it up. The normal is kept with them since
// it is the full test that costs the time.
//
// The method is Box3D's contact recycling (Erin Catto,
// https://github.com/erincatto/box3d); the rules and the code are our own.
//
// A contact is tested anew when
//   - a corner can have moved by k_move against the other hull,
//   - the arm of a point has turned by k_move, as on a turntable, where the
//     bodies turn together and the speed at an old arm points outward,
//   - a body has turned by more than k_turn, or
//   - a point has left the speculative margin, where a full test drops it.
// The normal alone is made anew as soon as a body has turned by more than
// k_lean: on a platform that tilts slowly an old one holds a small box long
// after it should slip. The arms may not go with it, since a box of a few
// centimeters leans by more than that in a column that stands.
//
// A contact without an area (m3HasArea) is kept for a much shorter way, k_thin,
// and for no more than a few steps while one of the two is awake. A box that is
// pushed over the seam of two others meets the far one's side along a line
// first. The line holds it, so it does not move, and by its way alone it would
// be held for good as by a wall. The steps are counted by the world's own, from
// a start that differs from pair to pair, so that not all are tested in one.
//
// The bound is a length and does not go with the size of the hulls: what moves
// a column is its sag, and gravity and the contact's frequency set that.

#include "kept_contact.h"

#include "manifold.h"

#include <float.h>
#include <math.h>
#include <string.h>

static const float k_move = 0.005f;
static const float k_thin = 0.0005f;
static const uint64_t k_thinSteps = 8;
static const float k_turn = 0.99619470f; // the cosine of half of 10 degrees
static const float k_lean = 0.99996192f; // the cosine of half of 1 degree

// From a's center of mass to b's.
static m3Vec3 Between(const m3World* world, int32_t a, int32_t b)
{
    const m3Transform* poseA = &world->bodies.transforms[a];
    const m3Transform* poseB = &world->bodies.transforms[b];
    m3Vec3 d = {(float)(poseB->p.x - poseA->p.x), (float)(poseB->p.y - poseA->p.y),
                (float)(poseB->p.z - poseA->p.z)};
    return m3Add3(d, m3Sub3(m3RotateVec3(poseB->q, world->bodies.localCenters[b]),
                            m3RotateVec3(poseA->q, world->bodies.localCenters[a])));
}

// The turn that takes was to now.
static m3Quat TurnBetween(m3Quat was, m3Quat now)
{
    m3Quat back = {-was.x, -was.y, -was.z, was.w};
    return m3MulQuat(now, back);
}

static float AbsDot(m3Quat a, m3Quat b)
{
    return m3AbsF(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
}

// How the two bodies have moved since the test. Points are taken as they were
// then, from a's center of mass.
typedef struct Motion
{
    m3Quat turnA;
    m3Quat turnB;
    m3Vec3 was; // from a's center to b's
    m3Vec3 now;
} Motion;

// How far a point of b has moved away from the point of a that was there.
static m3Vec3 Apart(const Motion* m, m3Vec3 at)
{
    m3Vec3 withB = m3Add3(m->now, m3RotateVec3(m->turnB, m3Sub3(at, m->was)));
    return m3Sub3(withB, m3RotateVec3(m->turnA, at));
}

// The most that a point of the shape's hull can have moved against the other
// body: the way of the hull's center, and what the turn adds at its corners.
static float MostMoved(const m3World* world, int32_t shape, const Motion* m, m3Quat rotation,
                       m3Vec3 center, float turn)
{
    if (world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        return FLT_MAX; // it has no end: the hull's own bound holds
    }
    const m3HullData* hull = m3ShapeHull(world, shape);
    float reach2 = 0.0f;
    for (int32_t i = 0; i < hull->vertexCount; ++i)
    {
        m3Vec3 d = m3Sub3(hull->vertices[i], hull->center);
        reach2 = m3MaxF(reach2, m3Dot3(d, d));
    }
    m3Vec3 local = m3Add3(world->shapes.shapeLocalPos[shape],
                          m3RotateVec3(world->shapes.shapeLocalRot[shape], hull->center));
    local = m3Sub3(local, world->bodies.localCenters[world->shapes.shapeBody[shape]]);
    m3Vec3 at = m3Add3(center, m3RotateVec3(rotation, local));
    return m3Length3(Apart(m, at)) + turn * sqrtf(reach2);
}

bool m3HasArea(const m3Manifold* manifold)
{
    // The two points furthest from each other, then the most that one lies off
    // the line through them.
    float far2 = 0.0f;
    m3Vec3 from = {0.0f, 0.0f, 0.0f};
    m3Vec3 along = {0.0f, 0.0f, 0.0f};
    for (int32_t i = 0; i < manifold->pointCount; ++i)
    {
        for (int32_t k = i + 1; k < manifold->pointCount; ++k)
        {
            m3Vec3 d = m3Sub3(manifold->points[k].anchorA, manifold->points[i].anchorA);
            if (m3Dot3(d, d) > far2)
            {
                far2 = m3Dot3(d, d);
                from = manifold->points[i].anchorA;
                along = d;
            }
        }
    }
    float off2 = 0.0f; // times far2
    for (int32_t i = 0; i < manifold->pointCount; ++i)
    {
        m3Vec3 c = m3Cross3(along, m3Sub3(manifold->points[i].anchorA, from));
        off2 = m3MaxF(off2, m3Dot3(c, c));
    }
    return manifold->pointCount >= 3 && far2 >= k_move * k_move && off2 >= k_move * k_move * far2;
}

bool m3NormalStands(const m3World* world, int32_t shapeA, int32_t shapeB, const m3FullTest* test)
{
    const m3Transform* xf = world->bodies.transforms;
    return AbsDot(test->rotationA, xf[world->shapes.shapeBody[shapeA]].q) > k_lean &&
           AbsDot(test->rotationB, xf[world->shapes.shapeBody[shapeB]].q) > k_lean;
}

// Whether a contact without an area is to be tested anew in this step. Between
// bodies that rest nothing changes, and it stays.
M3_NODISCARD static bool ThinIsDue(const m3World* world, int32_t shapeA, int32_t shapeB)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    bool stirs = (bodies->types[a] != (uint8_t)m3_staticBody && bodies->awake[a] != 0) ||
                 (bodies->types[b] != (uint8_t)m3_staticBody && bodies->awake[b] != 0);
    uint64_t start = (uint64_t)shapeA + (uint64_t)shapeB;
    return stirs && (world->stepCount + start) % k_thinSteps == 0;
}

bool m3KeepContact(const m3World* world, int32_t shapeA, int32_t shapeB, const m3FullTest* test,
                   const m3Manifold* last, m3Manifold* out)
{
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    m3Quat nowA = world->bodies.transforms[a].q;
    m3Quat nowB = world->bodies.transforms[b].q;
    // No test on record is all zeros, and no turn of zeros is near another.
    if (!m3MayKeep(world->shapes.shapeType, world->shapes.shapeSensor, shapeA, shapeB) ||
        !(AbsDot(test->rotationA, nowA) > k_turn && AbsDot(test->rotationB, nowB) > k_turn))
    {
        return false;
    }
    Motion m = {TurnBetween(test->rotationA, nowA), TurnBetween(test->rotationB, nowB),
                test->between, Between(world, a, b)};
    m3Quat t = TurnBetween(m.turnA, m.turnB);
    float turn = 2.0f * sqrtf(t.x * t.x + t.y * t.y + t.z * t.z);
    // The corners that can touch lie within both hulls' reach, so the smaller
    // of the two bounds holds: a floor's own corners are far away.
    m3Vec3 origin = {0.0f, 0.0f, 0.0f};
    bool area = m3HasArea(last);
    float most = area ? k_move : k_thin;
    if ((!area && ThinIsDue(world, shapeA, shapeB)) ||
        !(MostMoved(world, shapeA, &m, test->rotationA, origin, turn) < most ||
          MostMoved(world, shapeB, &m, test->rotationB, test->between, turn) < most))
    {
        return false;
    }
    *out = *last;
    m3Vec3 way = m3Sub3(m.now, m.was);
    for (int32_t k = 0; k < out->pointCount; ++k)
    {
        m3ManifoldPoint* point = &out->points[k];
        m3Vec3 goneA = m3Sub3(m3RotateVec3(m.turnA, point->anchorA), point->anchorA);
        m3Vec3 goneB = m3Sub3(m3RotateVec3(m.turnB, point->anchorB), point->anchorB);
        point->separation =
            test->separations[k] + m3Dot3(m3Add3(way, m3Sub3(goneB, goneA)), out->normal);
        if (!(m3Dot3(goneA, goneA) < most * most && m3Dot3(goneB, goneB) < most * most &&
              point->separation <= M3_SPECULATIVE_DISTANCE))
        {
            return false;
        }
        point->flags |= 1; // its impulse goes on with it
    }
    return true;
}

// Whether a contact holds a pair that only meets on its way (contact_meet.c):
// it moves too far to keep that.
M3_NODISCARD static bool MeetsFurtherOff(const m3Manifold* found)
{
    float furthest = 0.0f;
    for (int32_t k = 0; k < found->pointCount; ++k)
    {
        furthest = m3MaxF(furthest, found->points[k].separation);
    }
    return furthest > M3_SPECULATIVE_DISTANCE;
}

m3FullTest m3RecordFullTest(const m3World* world, int32_t shapeA, int32_t shapeB,
                            const m3Manifold* found)
{
    m3FullTest test;
    memset(&test, 0, sizeof(test));
    if (!m3MayKeep(world->shapes.shapeType, world->shapes.shapeSensor, shapeA, shapeB) ||
        found->pointCount == 0 || MeetsFurtherOff(found))
    {
        return test;
    }
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    test.rotationA = world->bodies.transforms[a].q;
    test.rotationB = world->bodies.transforms[b].q;
    test.between = Between(world, a, b);
    for (int32_t k = 0; k < found->pointCount; ++k)
    {
        test.separations[k] = found->points[k].separation;
    }
    return test;
}
