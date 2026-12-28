// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a bullet meets may move. If the bullet waited where they met while the
// other went on to where it ends, the two would be apart again when the next step
// looks for their contact. So they go on together along the other's way: all of
// it with a kinematic body, and with a dynamic one the part that its momentum
// takes both. Their velocities stay, and the next step's contact changes them.
//
// No result hangs on the order of the bullets. Each is swept against the ways the
// others really went. Then every dynamic body that was met gets one place on its way,
// the first that a bullet leaves it, and every bullet its way there. Only when all
// that is known are the bullets moved, and the bodies they met after them.

#include "bullets.h"

#include "continuous.h"
#include "fast_bodies.h"

M3_NODISCARD static bool IsAwakeBullet(const m3Bodies* bodies, int32_t body)
{
    return bodies->bulletFlags[body] != 0 && bodies->bodyPool.alive[body] != 0 &&
           bodies->awake[body] != 0 && bodies->types[body] == (uint8_t)m3_dynamicBody;
}

// Whether something ties a body to another: a joint, but for one that only keeps
// two bodies from colliding, or a particle of a soft body.
M3_NODISCARD static bool IsTied(const m3World* world, int32_t body)
{
    const m3Joints* joints = &world->joints;
    bool tied = false;
    for (int32_t j = joints->bodyJointHead[body]; j != -1 && !tied;
         j = joints->jointBodyA[j] == body ? joints->jointNextA[j] : joints->jointNextB[j])
    {
        tied = joints->jointType[j] != (uint8_t)m3_filterJoint;
    }
    const m3SoftBodies* soft = &world->softBodies;
    for (int32_t slot = 0; slot < soft->softPool.maxIndex && !tied; ++slot)
    {
        int32_t anchors = soft->softPool.alive[slot] != 0 ? soft->softAnchorCount[slot] : 0;
        for (int32_t a = 0; a < anchors; ++a)
        {
            tied = tied || soft->softAnchorBody[slot * M3_MAX_SOFTBODY_ANCHORS + a] == body;
        }
    }
    return tied;
}

// The part of what is left of a dynamic body's way that it goes with the bullet: by
// its mass, or by its dominance where that differs, as in a contact. A bullet that is
// locked against an axis holds it.
static float ShareOf(const m3World* world, int32_t body, int32_t bullet)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t over = (int32_t)bodies->dominance[body] - (int32_t)bodies->dominance[bullet];
    if (over == 0 && (bodies->bodyLocks[bullet] & 0x3Fu) != 0)
    {
        return 0.0f;
    }
    if (over != 0)
    {
        return over > 0 ? 1.0f : 0.0f;
    }
    float light = bodies->invMass[bullet];
    float sum = light + bodies->invMass[body];
    return sum > 0.0f ? light / sum : 0.0f;
}

// What becomes of a bullet and the body it met, which moves. A bullet that is tied
// is not taken along: a kinematic body goes on without it, and a dynamic one waits.
// One that is tied itself is not made to wait. It takes along what is no heavier.
static void Decide(const m3World* world, int32_t bullet, m3BulletHit* hit)
{
    bool kinematic = world->bodies.types[hit->met] == (uint8_t)m3_kinematicBody;
    hit->tied = IsTied(world, bullet);
    float share = kinematic ? 1.0f : (hit->tied ? 0.0f : ShareOf(world, hit->met, bullet));
    hit->alone = kinematic || IsTied(world, hit->met);
    hit->goes = !(kinematic && hit->tied) && !(hit->alone && share < 0.5f);
    hit->part = (hit->alone ? 1.0f : share) * (1.0f - hit->fraction);
}

// How far a bullet may be pressed into what it lies on. With 5 mm the next step takes
// it for a deep contact, and a ball a thousand times as heavy drives it under a plane.
static const float s_most = 0.001f;

// What touches something else is not turned with what it met: that would press one end
// of it in.
static const m3Quat s_none = {0.0f, 0.0f, 0.0f, 1.0f};

// A way without its parts along the axes that a body is locked against.
static m3Vec3 WithoutLocks(const m3World* world, int32_t body, m3Vec3 way)
{
    uint8_t locks = world->bodies.bodyLocks[body];
    return (m3Vec3){(locks & 1u) != 0 ? 0.0f : way.x, (locks & 2u) != 0 ? 0.0f : way.y,
                    (locks & 4u) != 0 ? 0.0f : way.z};
}

// How a bullet at xf goes on with the body it met, from its impact to a place on
// that body's way: the way of its center, and its turn.
static m3Vec3 WayWith(const m3Sweeper* first, const m3Transform* xf, float place, m3Quat* turn)
{
    const m3World* world = first->world;
    int32_t body = first->body;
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
    m3Vec3 way = {(float)to.p.x + held.x, (float)to.p.y + held.y, (float)to.p.z + held.z};
    return WithoutLocks(world, body, way);
}

// Moves a bullet on from where it is, for a part of the step, and returns the way
// there, to be swept against what else is on it.
static m3Sweeper GoOn(const m3Sweeper* first, float part, m3Vec3 way, m3Quat turn)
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
    leg.carrier = first->met;
    leg.from = first->fraction;
    leg.to = first->fraction + part;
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

// The bullets' part of a step, and what they work in.
typedef struct Flight
{
    m3World* world;
    const m3Pos3* com0;
    const m3Quat* rot0;
    const m3ContactPlan* solved;
    uint8_t* marks;
    m3BulletHit* hits;
} Flight;

// A bullet's way up to what it met.
static m3Sweeper FirstOf(const Flight* f, int32_t body)
{
    m3Sweeper sw = m3MakeSweeper(f->world, body, f->com0, f->rot0, f->solved);
    sw.met = f->hits[body].met;
    sw.fraction = f->hits[body].fraction;
    return sw;
}

// How a bullet goes on from its impact, up to a place on the way of what it met.
static m3Vec3 WayTo(const Flight* f, int32_t body, float place)
{
    m3Sweeper sw = FirstOf(f, body);
    m3Transform own = f->world->bodies.transforms[body];
    m3PutBack(&sw);
    m3Quat turn;
    m3Vec3 way = WayWith(&sw, &f->world->bodies.transforms[body], place, &turn);
    f->world->bodies.transforms[body] = own;
    return way;
}

// How far a way that a bullet goes from its impact on takes it into another body,
// which goes on for a part of the step meanwhile. into is the way into it. One that has
// no more weight than the bullet does not push it.
static float GoesInto(const Flight* f, int32_t body, int32_t other, float part, m3Vec3 into)
{
    m3Vec3 way = f->hits[body].way;
    m3Vec3 its = {0.0f, 0.0f, 0.0f};
    if (f->world->bodies.types[other] != (uint8_t)m3_staticBody)
    {
        m3Sweep sweep = m3BodySweep(f->world, other, f->com0, f->rot0, f->com0[other]);
        its = m3MulSV3(part, m3Sub3(sweep.c2, sweep.c1));
    }
    float gone = m3Dot3(m3Sub3(way, its), into);
    const m3Bodies* bodies = &f->world->bodies;
    bool outweighs = bodies->types[other] != (uint8_t)m3_dynamicBody ||
                     bodies->dominance[other] > bodies->dominance[body] ||
                     (bodies->dominance[other] == bodies->dominance[body] &&
                      bodies->invMass[other] < bodies->invMass[body]);
    return outweighs ? gone : m3MinF(gone, m3Dot3(way, into));
}

// Takes out of a bullet's way what goes into a contact by the end of the step, along
// the axes it is free to move on. Returns whether there was any.
M3_NODISCARD static bool TakeOut(const Flight* f, int32_t body, int32_t other, m3Vec3 into,
                                 bool last)
{
    m3BulletHit* hit = &f->hits[body];
    float gone = GoesInto(f, body, other, 1.0f - hit->fraction, into);
    if (!(gone > 0.0f))
    {
        return false;
    }
    m3Vec3 free = WithoutLocks(f->world, body, into);
    float share = m3Dot3(free, free);
    bool stays = share < 0.01f || (last && gone > s_most);
    hit->way = m3Sub3(hit->way, stays ? hit->way : m3MulSV3(gone / share, free));
    return gone > s_most;
}

// Whether a bullet's way on asks its contacts: it has some, it met what moves, and
// that changes its way.
M3_NODISCARD static bool Asks(const Flight* f, int32_t body)
{
    return (f->marks[body] & m3_markRests) != 0 && f->hits[body].met >= 0 && !f->hits[body].free;
}

// One look at the step's contacts of the bullets, but for those with what they met.
// The first look (note) notes how far the ways of those that go on with a dynamic body
// go into them, while that waits. The later ones take out of every way what does.
// That can bring it back into another contact, so they return whether any did. After
// the last one such a bullet stays.
M3_NODISCARD static bool LookAtContacts(const Flight* f, bool note, bool last)
{
    bool again = false;
    for (int32_t i = 0; i < f->solved->count; ++i)
    {
        const m3ContactConstraint* contact = &f->solved->constraints[i];
        const int32_t bodies[2] = {contact->bodyA, contact->bodyB};
        for (int32_t k = 0; k < 2; ++k)
        {
            int32_t body = bodies[k];
            int32_t other = bodies[1 - k];
            m3BulletHit* hit = &f->hits[body];
            if ((f->marks[body] & m3_markRests) == 0 || hit->met < 0 || hit->met == other)
            {
                continue;
            }
            m3Vec3 into = k == 0 ? contact->normal : m3Neg3(contact->normal);
            if (note)
            {
                hit->into = m3MaxF(hit->into, GoesInto(f, body, other, hit->part, into));
            }
            else if (Asks(f, body))
            {
                again = TakeOut(f, body, other, into, last) || again;
            }
        }
    }
    return again;
}

// How far along its way a dynamic body gets with a bullet that met it: no further
// than its share, than to what is in the bullet's way, or than what the bullet lies
// on gives.
static float PlaceWith(const Flight* f, int32_t body)
{
    m3World* world = f->world;
    const m3BulletHit* hit = &f->hits[body];
    float left = hit->part;
    if (!(left > 0.0f))
    {
        return hit->fraction;
    }
    m3Sweeper first = FirstOf(f, body);
    m3Transform own = world->bodies.transforms[body];
    m3PutBack(&first);
    m3Quat turn;
    m3Vec3 way = WayWith(&first, &world->bodies.transforms[body], hit->fraction + left, &turn);
    bool rests = (f->marks[body] & m3_markRests) != 0;
    m3Sweeper leg = GoOn(&first, left, way, rests ? s_none : turn);
    m3FindImpact(&leg);
    world->bodies.transforms[body] = own;
    float into = leg.fraction * hit->into;
    left *= leg.fraction * (into > s_most ? s_most / into : 1.0f);
    return hit->fraction + left;
}

// Where on the way of what it met a bullet ends.
static float PlaceOf(const Flight* f, int32_t body)
{
    const m3BulletHit* hit = &f->hits[body];
    float place = hit->goes ? (hit->alone ? 1.0f : f->hits[hit->met].place) : hit->fraction;
    return m3MaxF(place, hit->fraction);
}

// Puts a bullet where it ends.
static void PlaceBullet(const Flight* f, int32_t body)
{
    m3World* world = f->world;
    const m3BulletHit* hit = &f->hits[body];
    m3Transform* xf = &world->bodies.transforms[body];
    uint8_t marks = f->marks[body];
    m3Sweeper sw = FirstOf(f, body);
    if (!hit->free)
    {
        m3PutBack(&sw);
    }
    if (sw.fraction < 1.0f || (marks & (m3_markFast | m3_markDeep)) != 0)
    {
        m3HoldInFront(&sw);
    }
    if (hit->met >= 0 && !hit->free)
    {
        float place = hit->tied ? 1.0f : PlaceOf(f, body);
        m3Quat turn = s_none;
        m3Vec3 way = hit->way;
        if ((marks & m3_markRests) == 0 && !hit->tied)
        {
            way = place > hit->fraction ? WayWith(&sw, xf, place, &turn) : way;
        }
        if (m3Dot3(way, way) > 0.0f || turn.w != 1.0f)
        {
            m3Sweeper leg = GoOn(&sw, place - hit->fraction, way, turn);
            m3FindImpact(&leg);
            m3PutBack(&leg);
            m3HoldInFront(&leg);
        }
    }
    xf->p = m3HoldPosition(xf->p);
}

// Marks the bullets that have a contact.
static void MarkResting(const Flight* f)
{
    const uint8_t* bullets = f->world->bodies.bulletFlags;
    for (int32_t i = 0; i < f->solved->count; ++i)
    {
        int32_t a = f->solved->constraints[i].bodyA;
        int32_t b = f->solved->constraints[i].bodyB;
        f->marks[a] |= bullets[a] != 0 ? m3_markRests : 0;
        f->marks[b] |= bullets[b] != 0 ? m3_markRests : 0;
    }
}

// The way on of a bullet that is tied. Its joints know of its own way, so it loses no
// more of that than what goes into the body it met, which waits or goes on.
static void KeepWay(const Flight* f, const m3Sweeper* sw, m3BulletHit* hit)
{
    float left = 1.0f - sw->fraction;
    m3Vec3 rest = m3MulSV3(left, m3Sub3(sw->sweep.c2, sw->sweep.c1));
    float gone = -m3Dot3(rest, sw->normal);
    if (hit->alone)
    {
        m3Sweep its = m3BodySweep(f->world, sw->met, f->com0, f->rot0, sw->base);
        float ahead = -left * m3Dot3(m3Sub3(its.c2, its.c1), sw->normal);
        gone = m3MinF(gone, gone - ahead);
    }
    gone = m3MaxF(gone, 0.0f);
    hit->free = gone <= s_most;
    hit->way = m3Add3(rest, m3MulSV3(gone, sw->normal));
}

// Sweeps each bullet and notes what it met. Returns whether one that has a contact met
// what moves.
M3_NODISCARD static bool SweepAll(const Flight* f)
{
    bool pressed = false;
    for (int32_t i = 0; i < f->world->bodies.bodyPool.maxIndex; ++i)
    {
        m3BulletHit* hit = &f->hits[i];
        *hit = (m3BulletHit){.met = -1, .fraction = 1.0f, .place = 1.0f};
        if (!IsAwakeBullet(&f->world->bodies, i))
        {
            continue;
        }
        m3Sweeper sw = FirstOf(f, i);
        m3FindImpact(&sw);
        hit->fraction = sw.fraction;
        if (sw.met < 0 || m3Stands(f->world, sw.met))
        {
            continue; // it stays there, as at a wall
        }
        hit->met = sw.met;
        Decide(f->world, i, hit);
        if (hit->tied)
        {
            KeepWay(f, &sw, hit);
        }
        if ((f->marks[i] & m3_markRests) != 0)
        {
            pressed = true;
            if (hit->goes && !hit->alone)
            {
                hit->way = WayTo(f, i, hit->fraction + hit->part);
            }
        }
    }
    return pressed;
}

// Gives every dynamic body that was met its place, and every bullet that has contacts
// its way there, without what goes into them.
static void Settle(const Flight* f, bool pressed)
{
    int32_t count = f->world->bodies.bodyPool.maxIndex;
    bool noted = pressed && LookAtContacts(f, true, false);
    M3_ASSERT(!noted);
    (void)noted;
    for (int32_t i = 0; i < count; ++i)
    {
        const m3BulletHit* hit = &f->hits[i];
        if (hit->goes && !hit->alone)
        {
            f->hits[hit->met].place = m3MinF(f->hits[hit->met].place, PlaceWith(f, i));
        }
    }
    for (int32_t i = 0; pressed && i < count; ++i)
    {
        m3BulletHit* hit = &f->hits[i];
        if (hit->met >= 0 && !hit->tied && (f->marks[i] & m3_markRests) != 0)
        {
            hit->way = hit->goes ? WayTo(f, i, PlaceOf(f, i)) : (m3Vec3){0.0f, 0.0f, 0.0f};
        }
    }
    const int32_t looks = 8; // a groove of 60 degrees takes five of them at 40 m/s
    bool again = pressed;
    for (int32_t look = 1; again && look <= looks; ++look)
    {
        again = LookAtContacts(f, false, look == looks);
    }
}

void m3SweepBullets(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, uint8_t* marks, m3BulletHit* hits)
{
    const Flight f = {world, com0, rot0, solved, marks, hits};
    int32_t count = world->bodies.bodyPool.maxIndex;
    MarkResting(&f);
    m3GrowStrays(world, com0, rot0, marks);
    Settle(&f, SweepAll(&f));
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsAwakeBullet(&world->bodies, i))
        {
            PlaceBullet(&f, i);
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
