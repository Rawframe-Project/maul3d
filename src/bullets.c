// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a bullet meets may move. If the bullet waited where they met while the
// other went on to where it ends, the two would be apart again when the next step
// looks for their contact. So they go on together along the other's way: all of
// it with a kinematic body, and with a dynamic one the part that its momentum
// takes both. Their velocities stay, and the next step's contact changes them.
//
// Three passes, so that no result hangs on the order of the bullets. Each is swept
// against the ways the others really went. Then every dynamic body that was met
// gets one place on its way, the first that a bullet leaves it. Then the bullets
// go there with it, but for one that met it later on.

#include "bullets.h"

#include "continuous.h"
#include "fast_bodies.h"

M3_NODISCARD static bool IsAwakeBullet(const m3Bodies* bodies, int32_t body)
{
    return bodies->bulletFlags[body] != 0 && bodies->bodyPool.alive[body] != 0 &&
           bodies->awake[body] != 0 && bodies->types[body] == (uint8_t)m3_dynamicBody;
}

// The part of what is left of a body's way that it goes with the bullet: by its
// mass, or by its dominance where that differs, as in a contact. A bullet that is
// locked against an axis holds it.
static float ShareOf(const m3World* world, int32_t body, int32_t bullet)
{
    const m3Bodies* bodies = &world->bodies;
    if (bodies->types[body] == (uint8_t)m3_kinematicBody)
    {
        return 1.0f;
    }
    int32_t over = (int32_t)bodies->dominance[body] - (int32_t)bodies->dominance[bullet];
    if (over != 0)
    {
        return over > 0 ? 1.0f : 0.0f;
    }
    float light = bodies->invMass[bullet];
    float sum = light + bodies->invMass[body];
    return (bodies->bodyLocks[bullet] & 0x3Fu) == 0 && sum > 0.0f ? light / sum : 0.0f;
}

// How far a bullet may be pressed into what it lies on. With 5 mm the next step takes
// it for a deep contact, and a ball a thousand times as heavy drives it under a plane.
static const float s_most = 0.001f;

// What lies on something is not turned with what it met: that would press one end of
// it in.
static const m3Quat s_none = {0.0f, 0.0f, 0.0f, 1.0f};

// How a bullet at xf goes on with the body it met, from its impact to a place on
// that body's way: the way of its center, and its turn.
static m3Vec3 WayWith(const m3Sweeper* first, const m3Transform* xf, float place, m3Quat* turn)
{
    const m3World* world = first->world;
    int32_t body = first->body;
    uint8_t locks = world->bodies.bodyLocks[body];
    m3Vec3 center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    m3Pos3 base = {xf->p.x + (double)center.x, xf->p.y + (double)center.y,
                   xf->p.z + (double)center.z};
    m3Sweep its = m3BodySweep(world, first->met, first->com0, first->rot0, base);
    m3Transform from = m3GetSweepTransform(&its, first->fraction);
    m3Transform to = m3GetSweepTransform(&its, place);
    m3Quat back = {-from.q.x, -from.q.y, -from.q.z, from.q.w};
    // The bullet's center is the origin here.
    m3Vec3 held =
        m3RotateVec3(back, (m3Vec3){(float)-from.p.x, (float)-from.p.y, (float)-from.p.z});
    held = m3RotateVec3(to.q, held);
    *turn = m3MulQuat(to.q, back);
    return (m3Vec3){(locks & 1u) != 0 ? 0.0f : (float)to.p.x + held.x,
                    (locks & 2u) != 0 ? 0.0f : (float)to.p.y + held.y,
                    (locks & 4u) != 0 ? 0.0f : (float)to.p.z + held.z};
}

// Moves a bullet on from where it is, and returns the way there, to be swept
// against what stands.
static m3Sweeper GoOn(const m3Sweeper* first, m3Vec3 way, m3Quat turn)
{
    m3World* world = first->world;
    int32_t body = first->body;
    m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    m3Sweeper leg = *first;
    leg.base = (m3Pos3){xf->p.x + (double)center.x, xf->p.y + (double)center.y,
                        xf->p.z + (double)center.z};
    leg.fraction = 1.0f;
    leg.met = -1;
    leg.asked = -1;
    leg.bullet = false;
    leg.taken = true;
    leg.sweep.c1 = (m3Vec3){0.0f, 0.0f, 0.0f};
    leg.sweep.c2 = way;
    leg.sweep.q1 = xf->q;
    if ((world->bodies.bodyLocks[body] & 0x38u) == 0)
    {
        xf->q = m3NormalizeQuat(m3MulQuat(turn, xf->q));
    }
    leg.sweep.q2 = xf->q;
    center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    xf->p = (m3Pos3){leg.base.x + (double)way.x - (double)center.x,
                     leg.base.y + (double)way.y - (double)center.y,
                     leg.base.z + (double)way.z - (double)center.z};
    return leg;
}

// One look at the step's contacts with what stands: how far each bullet's way on
// goes into them, and with a kinematic body the way without that. Taking it out of
// one contact can bring it back into another. Returns whether a way still went into
// one; after the last look such a bullet stays where it is.
M3_NODISCARD static bool LookAtContacts(const m3World* world, const m3ContactPlan* solved,
                                        m3BulletHit* hits, bool last)
{
    bool again = false;
    for (int32_t i = 0; i < solved->count; ++i)
    {
        const m3ContactConstraint* contact = &solved->constraints[i];
        bool stillA = !hits[contact->bodyA].goes;
        m3BulletHit* hit = &hits[stillA ? contact->bodyB : contact->bodyA];
        if (!hit->goes || !m3Stands(world, stillA ? contact->bodyA : contact->bodyB))
        {
            continue;
        }
        m3Vec3 into = stillA ? m3Neg3(contact->normal) : contact->normal;
        float gone = m3Dot3(hit->way, into);
        hit->into = m3MaxF(hit->into, gone);
        if (gone > 0.0f && world->bodies.types[hit->met] == (uint8_t)m3_kinematicBody)
        {
            bool stays = last && gone > s_most;
            hit->way = m3Sub3(hit->way, stays ? hit->way : m3MulSV3(gone, into));
            again = again || gone > s_most;
        }
    }
    return again;
}

// How far along its way a dynamic body gets with a bullet that met it: no further
// than its share, than to what stands in the bullet's way, or than what the
// bullet lies on gives.
static float PlaceWith(const m3Sweeper* first, const m3BulletHit* hit, bool rests)
{
    m3World* world = first->world;
    float left = ShareOf(world, first->met, first->body) * (1.0f - first->fraction);
    if (!(left > 0.0f))
    {
        return first->fraction;
    }
    m3Transform own = world->bodies.transforms[first->body];
    m3PutBack(first);
    m3Quat turn;
    m3Vec3 way =
        WayWith(first, &world->bodies.transforms[first->body], first->fraction + left, &turn);
    m3Sweeper leg = GoOn(first, way, rests ? s_none : turn);
    m3FindImpact(&leg);
    world->bodies.transforms[first->body] = own;
    float into = leg.fraction * hit->into;
    left *= leg.fraction * (into > s_most ? s_most / into : 1.0f);
    return first->fraction + left;
}

// Puts a bullet where it ends.
static void PlaceBullet(m3Sweeper* sw, uint8_t marks, const m3BulletHit* hits)
{
    m3World* world = sw->world;
    const m3BulletHit* hit = &hits[sw->body];
    m3Transform* xf = &world->bodies.transforms[sw->body];
    m3PutBack(sw);
    if (sw->fraction < 1.0f || (marks & (m3_markFast | m3_markDeep)) != 0)
    {
        m3HoldInFront(sw);
    }
    bool stands = hit->goes && world->bodies.types[sw->met] == (uint8_t)m3_kinematicBody;
    float place = hit->goes && !stands ? hits[sw->met].place : 1.0f;
    if (hit->goes && place > sw->fraction)
    {
        m3Quat turn;
        m3Vec3 way = WayWith(sw, xf, place, &turn);
        bool rests = (marks & m3_markRests) != 0;
        m3Sweeper leg = GoOn(sw, stands && rests ? hit->way : way, rests ? s_none : turn);
        if (stands) // with a dynamic one it has been asked how far
        {
            m3FindImpact(&leg);
            m3PutBack(&leg);
        }
        m3HoldInFront(&leg);
    }
    xf->p = m3HoldPosition(xf->p);
}

static m3Sweeper SweeperOf(m3World* world, int32_t body, const m3Pos3* com0, const m3Quat* rot0,
                           const m3ContactPlan* solved, const m3BulletHit* hit)
{
    m3Sweeper sw = m3MakeSweeper(world, body, com0, rot0, solved);
    sw.met = hit->met;
    sw.fraction = hit->fraction;
    return sw;
}

// Marks the bullets that had a contact with what stands.
static void MarkResting(const m3World* world, const m3ContactPlan* solved, uint8_t* marks)
{
    for (int32_t i = 0; i < solved->count; ++i)
    {
        int32_t a = solved->constraints[i].bodyA;
        int32_t b = solved->constraints[i].bodyB;
        marks[a] |= world->bodies.bulletFlags[a] != 0 && m3Stands(world, b) ? m3_markRests : 0;
        marks[b] |= world->bodies.bulletFlags[b] != 0 && m3Stands(world, a) ? m3_markRests : 0;
    }
}

// Sweeps each bullet and notes what it met. Returns whether one lies on something
// and was met by what moves.
M3_NODISCARD static bool SweepAll(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                                  const m3ContactPlan* solved, const uint8_t* marks,
                                  m3BulletHit* hits)
{
    bool pressed = false;
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        m3BulletHit* hit = &hits[i];
        *hit = (m3BulletHit){.met = -1, .fraction = 1.0f, .place = 1.0f};
        if (!IsAwakeBullet(&world->bodies, i))
        {
            continue;
        }
        m3Sweeper sw = m3MakeSweeper(world, i, com0, rot0, solved);
        m3FindImpact(&sw);
        hit->met = sw.met;
        hit->fraction = sw.fraction;
        hit->goes = sw.met >= 0 && !m3Stands(world, sw.met);
        if (hit->goes && (marks[i] & m3_markRests) != 0)
        {
            m3Transform own = world->bodies.transforms[i];
            m3PutBack(&sw);
            m3Quat turn;
            float part = ShareOf(world, sw.met, i) * (1.0f - sw.fraction);
            hit->way = WayWith(&sw, &world->bodies.transforms[i], sw.fraction + part, &turn);
            world->bodies.transforms[i] = own;
            pressed = true;
        }
    }
    return pressed;
}

void m3SweepBullets(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, uint8_t* marks, m3BulletHit* hits)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t count = bodies->bodyPool.maxIndex;
    MarkResting(world, solved, marks);
    m3GrowStrays(world, com0, rot0, marks);
    if (SweepAll(world, com0, rot0, solved, marks, hits))
    {
        const int32_t looks = 8; // a groove of 60 degrees takes five of them at 40 m/s
        bool again = true;
        for (int32_t look = 1; again && look <= looks; ++look)
        {
            again = LookAtContacts(world, solved, hits, look == looks);
        }
    }
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t met = hits[i].met;
        if (hits[i].goes && bodies->types[met] == (uint8_t)m3_dynamicBody)
        {
            m3Sweeper sw = SweeperOf(world, i, com0, rot0, solved, &hits[i]);
            hits[met].place =
                m3MinF(hits[met].place, PlaceWith(&sw, &hits[i], (marks[i] & m3_markRests) != 0));
        }
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsAwakeBullet(bodies, i))
        {
            m3Sweeper sw = SweeperOf(world, i, com0, rot0, solved, &hits[i]);
            PlaceBullet(&sw, marks[i], hits);
        }
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (hits[i].place < 1.0f)
        {
            m3Sweeper sw = m3MakeSweeper(world, i, com0, rot0, solved);
            sw.fraction = hits[i].place;
            m3PutBack(&sw);
        }
    }
    m3RenewStrays(world, marks);
}
