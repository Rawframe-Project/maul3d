// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a bullet meets may move. If the bullet waited where they met while the
// other went on to where it ends, the two would be apart again when the next step
// looks for their contact. So they go on together along the other's way: all of
// it with a kinematic body, and with a dynamic one the part that its momentum
// takes both. Their velocities stay, and the next step's contact changes them.
//
// Every way that a bullet goes on from its impact takes the same four steps, whatever
// holds or carries it: Wish says where it would go and leaves the locked axes out,
// LookAtContacts takes out what goes into a contact, and GoOn sweeps what is left and
// is the one place that moves a bullet.
//
// No result hangs on the order of the bullets. Each is swept against the ways the
// others really went. Then every dynamic body that was met gets one place on its way,
// the first that a bullet leaves it, and every bullet its way there. Only when all
// that is known are the bullets moved, and the bodies they met after them.

#include "bullets.h"

#include "continuous.h"
#include "fast_bodies.h"
#include "ground_hold.h"
#include "sweeper.h"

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

// What becomes of a bullet and the body it met, which moves. A kinematic one goes on,
// and so does one that is tied to another, which waiting would tear apart. That one
// takes along what is no heavier.
static void Decide(const m3World* world, int32_t bullet, m3BulletHit* hit)
{
    bool kinematic = world->bodies.types[hit->met] == (uint8_t)m3_kinematicBody;
    hit->alone = kinematic || IsTied(world, hit->met);
    hit->goes = !hit->alone || kinematic || ShareOf(world, hit->met, bullet) >= 0.5f;
}

// The part of the step that a bullet would go on with what it met.
static float PartOf(const m3World* world, int32_t bullet, const m3BulletHit* hit)
{
    float share = hit->alone ? 1.0f : ShareOf(world, hit->met, bullet);
    return share * (1.0f - hit->fraction);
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

// A bullet's way up to its impact.
static m3Sweeper FirstOf(const Flight* f, int32_t body)
{
    m3Sweeper sw = m3MakeSweeper(f->world, body, f->com0, f->rot0, f->solved);
    sw.met = f->hits[body].met;
    sw.fraction = f->hits[body].fraction;
    return sw;
}

static m3Quat TurnFrom(m3Quat from, m3Quat to)
{
    return m3MulQuat(to, (m3Quat){-from.x, -from.y, -from.z, from.w});
}

// How a bullet would go on from its impact: the way of its center, and its turn. One
// that goes on with what it met goes to a place on that one's way. Any other stays.
static m3Vec3 Wish(const Flight* f, int32_t body, float place, m3Quat* turn)
{
    const m3BulletHit* hit = &f->hits[body];
    *turn = s_none;
    if (!hit->goes || !(place > hit->fraction))
    {
        return (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    m3Sweeper sw = FirstOf(f, body);
    m3Transform at = m3GetSweepTransform(&sw.sweep, hit->fraction);
    m3Vec3 center = m3RotateVec3(at.q, sw.sweep.localCenter);
    m3Pos3 base = {sw.base.x + at.p.x + (double)center.x, sw.base.y + at.p.y + (double)center.y,
                   sw.base.z + at.p.z + (double)center.z};
    m3Sweep its = m3BodySweep(f->world, hit->met, f->com0, f->rot0, base);
    m3Transform from = m3GetSweepTransform(&its, hit->fraction);
    m3Transform to = m3GetSweepTransform(&its, place);
    *turn = TurnFrom(from.q, to.q);
    // The bullet's center is the origin here.
    m3Vec3 held =
        m3RotateVec3(*turn, (m3Vec3){(float)-from.p.x, (float)-from.p.y, (float)-from.p.z});
    m3Vec3 way = (m3Vec3){(float)to.p.x + held.x, (float)to.p.y + held.y, (float)to.p.z + held.z};
    *turn = (f->marks[body] & m3_markRests) != 0 ? s_none : *turn;
    if ((f->world->bodies.bodyLocks[body] & 0x38u) != 0)
    {
        *turn = s_none;
    }
    return WithoutLocks(f->world, body, way);
}

// Notes what stopped a bullet on a way, in what of its hit is spent when it is moved: met
// is the dynamic body that did, or -1 for what stands, and way the unit way there.
static void NoteStopper(const Flight* f, int32_t body, const m3Sweeper* sw, m3Vec3 way)
{
    m3BulletHit* hit = &f->hits[body];
    int32_t met =
        sw->met >= 0 && f->world->bodies.types[sw->met] == (uint8_t)m3_dynamicBody ? sw->met : -1;
    bool goesOn = sw->carrier < 0 && sw->met >= 0; // with that, which does not stop it
    bool stops = sw->fraction < 1.0f && !goesOn;
    hit->met = met;
    hit->way = stops ? m3Normalize3(way) : (m3Vec3){0.0f, 0.0f, 0.0f};
}

// Moves a bullet to its impact and from there on, as far as that is free until a time
// of the step, and returns how much of the way that is. Without keep it is only asked.
static float GoOn(const Flight* f, int32_t body, float until, m3Vec3 way, m3Quat turn, bool keep)
{
    m3World* world = f->world;
    m3Transform* xf = &world->bodies.transforms[body];
    const m3Transform own = *xf;
    m3Sweeper first = FirstOf(f, body);
    m3PutBack(&first);
    if (keep && (first.fraction < 1.0f || (f->marks[body] & (m3_markFast | m3_markDeep)) != 0))
    {
        m3HoldInFront(&first);
    }
    if (keep)
    {
        NoteStopper(f, body, &first, m3Sub3(first.sweep.c2, first.sweep.c1));
    }
    float got = 1.0f;
    if (m3Dot3(way, way) > 0.0f || turn.w != 1.0f)
    {
        m3Vec3 center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
        m3Sweeper leg = first;
        leg.base = (m3Pos3){xf->p.x + (double)center.x, xf->p.y + (double)center.y,
                            xf->p.z + (double)center.z};
        leg.fraction = 1.0f;
        leg.met = -1;
        leg.asked = -1;
        leg.bullet = false;
        leg.carrier = first.met;
        leg.from = first.fraction;
        leg.to = until;
        leg.sweep.c1 = (m3Vec3){0.0f, 0.0f, 0.0f};
        leg.sweep.c2 = way;
        leg.sweep.q1 = xf->q;
        xf->q = m3NormalizeQuat(m3MulQuat(turn, xf->q));
        leg.sweep.q2 = xf->q;
        center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
        xf->p = (m3Pos3){leg.base.x + (double)way.x - (double)center.x,
                         leg.base.y + (double)way.y - (double)center.y,
                         leg.base.z + (double)way.z - (double)center.z};
        m3FindImpact(&leg);
        got = leg.fraction;
        if (keep)
        {
            m3PutBack(&leg);
            m3HoldInFront(&leg);
            NoteStopper(f, body, &leg, way);
        }
    }
    xf->p = m3HoldPosition(xf->p);
    *xf = keep ? *xf : own;
    return got;
}

// The way of a body for a part of the step.
static m3Vec3 WayOf(const Flight* f, int32_t body, float part)
{
    if (f->world->bodies.types[body] == (uint8_t)m3_staticBody)
    {
        return (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    m3Sweep sweep = m3BodySweep(f->world, body, f->com0, f->rot0, f->com0[body]);
    return m3MulSV3(part, m3Sub3(sweep.c2, sweep.c1));
}

// How far the way that a bullet goes on takes it into a body it has a contact with,
// which goes on for a part of the step meanwhile. into is the way into it. One that has
// no more weight than the bullet does not push it.
static float GoesInto(const Flight* f, int32_t body, int32_t other, float part, m3Vec3 into)
{
    const m3Bodies* bodies = &f->world->bodies;
    float own = m3Dot3(f->hits[body].way, into);
    float gone = own - m3Dot3(WayOf(f, other, part), into);
    bool outweighs = bodies->types[other] != (uint8_t)m3_dynamicBody ||
                     bodies->dominance[other] > bodies->dominance[body] ||
                     (bodies->dominance[other] == bodies->dominance[body] &&
                      bodies->invMass[other] < bodies->invMass[body]);
    return outweighs ? gone : m3MinF(gone, own);
}

// Takes out of a bullet's way what goes into a body, along the axes it is free to move
// on. Returns whether there was any.
M3_NODISCARD static bool TakeOut(const Flight* f, int32_t body, float gone, m3Vec3 into, bool last)
{
    m3BulletHit* hit = &f->hits[body];
    m3Vec3 free = WithoutLocks(f->world, body, into);
    float share = m3Dot3(free, free);
    // Locked against most of a push it cannot get out of its way, and only loses its own
    // part of it.
    gone = share < 0.01f ? m3MinF(gone, m3Dot3(hit->way, free)) : gone;
    if (!(gone > 0.0f))
    {
        return false;
    }
    bool stays = last && gone > s_most;
    hit->way = m3Sub3(hit->way, stays ? hit->way : m3MulSV3(gone / share, free));
    return gone > s_most;
}

// One look at the step's contacts of the bullets that met something, but for those with
// what they met. The first look (note) notes how far the ways of those that go on with
// a dynamic body go into them, while that waits. The later ones take out of every way
// what does. That can bring it back into another contact, so they return whether any
// did. After the last one such a bullet stays.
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
            if (hit->met < 0 || hit->met == other)
            {
                continue;
            }
            m3Vec3 into = k == 0 ? contact->normal : m3Neg3(contact->normal);
            if (note)
            {
                hit->into =
                    m3MaxF(hit->into, GoesInto(f, body, other, PartOf(f->world, body, hit), into));
                continue;
            }
            float gone = GoesInto(f, body, other, 1.0f - hit->fraction, into);
            again = TakeOut(f, body, gone, into, last) || again;
        }
    }
    return again;
}

// How far along its way a dynamic body gets with a bullet that met it: no further
// than its share, than to what is in the bullet's way, or than what the bullet lies
// on gives.
static float PlaceWith(const Flight* f, int32_t body)
{
    const m3BulletHit* hit = &f->hits[body];
    float part = PartOf(f->world, body, hit);
    float until = hit->fraction + part;
    m3Quat turn;
    (void)Wish(f, body, until, &turn); // the way is noted already
    float got = GoOn(f, body, until, hit->way, turn, false);
    float into = got * hit->into;
    return hit->fraction + part * got * (into > s_most ? s_most / into : 1.0f);
}

// Until when a bullet goes on: with a dynamic body as far as that one gets.
static float PlaceOf(const Flight* f, int32_t body)
{
    const m3BulletHit* hit = &f->hits[body];
    bool shares = hit->goes && !hit->alone;
    return shares ? m3MaxF(f->hits[hit->met].place, hit->fraction) : 1.0f;
}

// Marks the bullets that have a contact and what touches them, and finds what each body
// that touches two heavier ones rests on: the heavier of those, or that in the lower slot.
static void MarkResting(const Flight* f)
{
    const m3Bodies* bodies = &f->world->bodies;
    for (int32_t i = 0; i < bodies->bodyPool.maxIndex; ++i)
    {
        f->hits[i].rests = -1;
        f->hits[i].pressed = false;
    }
    for (int32_t i = 0; i < f->solved->count; ++i)
    {
        const int32_t pair[2] = {f->solved->constraints[i].bodyA, f->solved->constraints[i].bodyB};
        for (int32_t k = 0; k < 2; ++k)
        {
            int32_t other = pair[1 - k];
            m3BulletHit* hit = &f->hits[pair[k]];
            if (bodies->bulletFlags[pair[k]] != 0 || bodies->bulletFlags[other] != 0)
            {
                f->marks[pair[k]] |= m3_markRests;
            }
            if (!(bodies->invMass[other] < bodies->invMass[pair[k]]) || other == hit->rests)
            {
                continue;
            }
            hit->pressed = hit->rests >= 0;
            if (!hit->pressed || bodies->invMass[other] < bodies->invMass[hit->rests] ||
                (bodies->invMass[other] == bodies->invMass[hit->rests] && other < hit->rests))
            {
                hit->rests = other;
            }
        }
    }
}

// Sweeps each bullet and notes what it met, if that moves and the bullet is free: any
// other stays there, as at a wall. Returns whether any did.
M3_NODISCARD static bool SweepAll(const Flight* f)
{
    bool any = false;
    for (int32_t i = 0; i < f->world->bodies.bodyPool.maxIndex; ++i)
    {
        m3BulletHit* hit = &f->hits[i];
        *hit = (m3BulletHit){
            .met = -1, .rests = hit->pressed ? hit->rests : -1, .fraction = 1.0f, .place = 1.0f};
        if (!IsAwakeBullet(&f->world->bodies, i))
        {
            continue;
        }
        m3Sweeper sw = FirstOf(f, i);
        m3FindImpact(&sw);
        hit->fraction = sw.fraction;
        if (sw.met < 0 || m3Stands(f->world, sw.met))
        {
            continue;
        }
        if (IsTied(f->world, i))
        {
            // Its joints know of its own way only, so nothing takes it along, and what
            // runs into it goes past it.
            hit->fraction = (f->marks[i] & m3_markFast) != 0 ? hit->fraction : 1.0f;
        }
        else
        {
            any = true;
            hit->met = sw.met;
            Decide(f->world, i, hit);
            m3Quat turn;
            hit->way = Wish(f, i, hit->fraction + PartOf(f->world, i, hit), &turn);
        }
    }
    return any;
}

// Gives every dynamic body that was met its place, and every bullet that met something
// its way on, without what goes into its contacts.
static void Settle(const Flight* f)
{
    int32_t count = f->world->bodies.bodyPool.maxIndex;
    bool took = LookAtContacts(f, true, false);
    M3_ASSERT(!took); // it only notes
    (void)took;
    for (int32_t i = 0; i < count; ++i)
    {
        const m3BulletHit* hit = &f->hits[i];
        if (hit->goes && !hit->alone)
        {
            f->hits[hit->met].place = m3MinF(f->hits[hit->met].place, PlaceWith(f, i));
        }
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (f->hits[i].met >= 0)
        {
            m3Quat turn;
            f->hits[i].way = Wish(f, i, PlaceOf(f, i), &turn);
        }
    }
    const int32_t looks = 8; // a groove of 60 degrees takes five of them at 40 m/s
    bool again = true;
    for (int32_t look = 1; again && look <= looks; ++look)
    {
        again = LookAtContacts(f, false, look == looks);
    }
}

// What a bullet met is what it rests on, and what touches the bullet, unless they touch
// something as heavy.
static void RestOnMet(const Flight* f)
{
    const float* invMass = f->world->bodies.invMass;
    for (int32_t i = 0; i < f->solved->count; ++i)
    {
        const m3ContactConstraint* contact = &f->solved->constraints[i];
        const int32_t pair[2] = {contact->bodyA, contact->bodyB};
        for (int32_t k = 0; k < 2; ++k)
        {
            int32_t met = f->hits[pair[k]].met;
            int32_t other = pair[1 - k];
            int32_t* rests = &f->hits[other].rests;
            if (met >= 0 && met != other && invMass[met] < invMass[*rests >= 0 ? *rests : other])
            {
                *rests = met;
            }
        }
    }
    for (int32_t i = 0; i < f->world->bodies.bodyPool.maxIndex; ++i)
    {
        m3BulletHit* hit = &f->hits[i];
        if (hit->met >= 0 && invMass[hit->met] < invMass[hit->rests >= 0 ? hit->rests : i])
        {
            hit->rests = hit->met;
        }
    }
}

void m3SweepBullets(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, uint8_t* marks, m3BulletHit* hits)
{
    const Flight f = {world, com0, rot0, solved, marks, hits};
    int32_t count = world->bodies.bodyPool.maxIndex;
    MarkResting(&f);
    m3GrowStrays(world, com0, rot0, marks);
    if (SweepAll(&f))
    {
        RestOnMet(&f);
        Settle(&f);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsAwakeBullet(&world->bodies, i))
        {
            float until = PlaceOf(&f, i);
            m3Quat turn;
            (void)Wish(&f, i, until, &turn);
            (void)GoOn(&f, i, until, hits[i].way, turn, true);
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
    for (int32_t i = 0; i < count; ++i)
    {
        // A bullet may press what it touches through ground that moves, too.
        if (((marks[i] & m3_markRests) != 0 || IsAwakeBullet(&world->bodies, i)) &&
            world->bodies.types[i] == (uint8_t)m3_dynamicBody && !IsTied(world, i))
        {
            const m3Guard guard = {hits[i].rests, hits[i].met, hits[i].way};
            m3HoldOnMoving(world, com0, rot0, solved, i, &guard);
        }
    }
    m3RenewStrays(world, marks);
}
