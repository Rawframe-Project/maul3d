// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A contact is made while the two are still up to 2 cm apart, and it has the
// direction from the one to the other as the step begins. For a face that is
// the direction they will meet in. At an edge or a corner it turns as the
// body goes on: a ball that falls past an edge gets a plane that leans in its
// way, and one that runs against a low step gets a steeper slope than there
// is.
//
// So a contact with an edge or a corner that is still apart, and would push
// within the step, is asked for anew where the two will be when they meet.
//
// It is the pair that looks ahead, not each of its contacts, and what it gives
// up is measured by the body: setting a contact aside may leave no point of
// the body deeper after the step than keeping it would. So the pair's motion is
// followed once, and all it meets is held, in as many directions as a pair can
// have, also where it had fewer before. What is met in the direction of
// another contact joins it with its points. What is still apart when the step
// ends is held as it lies then: it pushes nothing if the bodies go their way,
// and is there if another contact turns them.
//
// A contact with a face stays as it is, also where the body will have left the
// face when it meets it: the ground that goes on there may be too far for a
// contact yet, or its edge set aside for this very face (contact_seams.c), and
// the body would have nothing under it for a step.

#include "contact_ahead.h"

#include "contact_surface.h"
#include "further.h"
#include "manifold.h"
#include "narrowphase.h"

#include <string.h>

// How often a contact is asked for on the way.
#define LOOKS 8

// A body's motion in the step, with the mean of what gravity adds to it over
// the substeps: each moves the body at the speed it ends with. What holds the
// body changes v on the way; the body had gone some way until then.
typedef struct Motion
{
    int32_t body;
    m3Transform start;
    m3Vec3 v;
    m3Vec3 w;
    m3Vec3 gone;
    float since;
} Motion;

static Motion MotionOf(const m3World* world, int32_t body, float dt, float h)
{
    Motion m = {body,
                world->bodies.transforms[body],
                world->bodies.linearVelocities[body],
                world->bodies.angularVelocities[body],
                {0.0f, 0.0f, 0.0f},
                0.0f};
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
    {
        float fall = 0.5f * (dt + h) * world->bodies.gravityScales[body];
        m.v = m3Add3(m.v, m3MulSV3(fall, world->gravity));
    }
    uint8_t locks = world->bodies.bodyLocks[body];
    m.v = (m3Vec3){(locks & 1u) != 0 ? 0.0f : m.v.x, (locks & 2u) != 0 ? 0.0f : m.v.y,
                   (locks & 4u) != 0 ? 0.0f : m.v.z};
    m.w = (m3Vec3){(locks & 8u) != 0 ? 0.0f : m.w.x, (locks & 16u) != 0 ? 0.0f : m.w.y,
                   (locks & 32u) != 0 ? 0.0f : m.w.z};
    return m;
}

// How far a body's center has gone after a time.
static m3Vec3 GoneAfter(const Motion* m, float t)
{
    return m3Add3(m->gone, m3MulSV3(t - m->since, m->v));
}

// Puts a body where it is after a time, turned about its center of mass.
static void MoveTo(m3World* world, const Motion* m, float t)
{
    m3Vec3 center = world->bodies.localCenters[m->body];
    m3Quat q = m3IntegrateRotation(m->start.q, m3MulSV3(t, m->w));
    m3Vec3 from = m3RotateVec3(m->start.q, center);
    m3Vec3 to = m3RotateVec3(q, center);
    m3Vec3 gone = GoneAfter(m, t);
    m3Transform xf = {{m->start.p.x + (double)(from.x - to.x) + (double)gone.x,
                       m->start.p.y + (double)(from.y - to.y) + (double)gone.y,
                       m->start.p.z + (double)(from.z - to.z) + (double)gone.z},
                      q};
    world->bodies.transforms[m->body] = xf;
}

// How fast a point of a contact goes: B's against A's.
static m3Vec3 WayOf(const Motion* a, const Motion* b, const m3ManifoldPoint* p)
{
    return m3Sub3(m3Add3(b->v, m3Cross3(b->w, p->anchorB)),
                  m3Add3(a->v, m3Cross3(a->w, p->anchorA)));
}

// When the first of a contact's points meets its plane: at once if one is
// there already, FLT_MAX if none ever is. aside is how fast that point goes
// along the plane.
static float MeetsAt(const m3Manifold* manifold, const Motion* a, const Motion* b, float* aside)
{
    float first = FLT_MAX;
    *aside = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        m3Vec3 way = WayOf(a, b, p);
        float closing = -m3Dot3(way, manifold->normal);
        float t =
            p->separation <= 0.0f ? 0.0f : (closing > 0.0f ? p->separation / closing : FLT_MAX);
        if (t < first)
        {
            first = t;
            *aside = m3Length3(m3Add3(way, m3MulSV3(closing, manifold->normal)));
        }
    }
    return first;
}

static float LeastSeparation(const m3Manifold* manifold)
{
    float least = FLT_MAX;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        least = m3MinF(least, manifold->points[k].separation);
    }
    return least;
}

#define MAX_WAYS (1 + M3_MAX_FURTHER)

// A contact that holds the pair in this step, as far apart as when the step
// begins. The place is that of the contact it was then, or -1 for one that is
// found on the way.
typedef struct Holder
{
    m3Manifold contact;
    int32_t place;
    bool aside;
} Holder;

// A pair that looks ahead.
typedef struct Pair
{
    m3World* world;
    int32_t shapes[2];
    Motion motions[2];
    float dt;
    m3Manifold old[MAX_WAYS];
    bool aside[MAX_WAYS];
    bool ownFace[MAX_WAYS]; // see m3ContactConstraint
    bool turns[MAX_WAYS];
    int32_t count;
    bool many;    // one of the two is ground in many pieces
    int32_t room; // how many contacts it can have
    Holder holders[MAX_WAYS];
    int32_t held;
    bool met; // something on the way
} Pair;

// How far a point of a contact has gone along a normal after a time: B's
// against A's.
static float PointGone(const Pair* pair, const m3ManifoldPoint* p, m3Vec3 normal, float t)
{
    const Motion* a = &pair->motions[0];
    const Motion* b = &pair->motions[1];
    // Had both their speed from the start they went t times that, and what
    // stopped them on the way is the rest.
    m3Vec3 stopped = m3Sub3(m3Sub3(b->gone, m3MulSV3(b->since, b->v)),
                            m3Sub3(a->gone, m3MulSV3(a->since, a->v)));
    return t * m3Dot3(WayOf(a, b, p), normal) + m3Dot3(stopped, normal);
}

// A point found after a time, as far apart as it is now along a normal.
static m3ManifoldPoint AsNow(const Pair* pair, const m3ManifoldPoint* point, m3Vec3 normal, float t)
{
    m3ManifoldPoint p = *point;
    p.separation -= PointGone(pair, point, normal, t);
    return p;
}

// Where a point is on the body that meets the ground. The ground's own places
// pass by as the body goes on.
static m3Vec3 OnBody(const Pair* pair, const m3ManifoldPoint* point)
{
    uint8_t type = pair->world->shapes.shapeType[pair->shapes[0]];
    return m3ManyPieces(type) ? point->anchorB : point->anchorA;
}

// The point of a contact at the same place of the body, or -1.
static int32_t SamePlace(const Pair* pair, const m3Manifold* contact, const m3ManifoldPoint* point)
{
    const float near = 0.005f;
    for (int32_t k = 0; k < contact->pointCount; ++k)
    {
        m3Vec3 off = m3Sub3(OnBody(pair, &contact->points[k]), OnBody(pair, point));
        if (m3Dot3(off, off) < near * near)
        {
            return k;
        }
    }
    return -1;
}

// How far apart a contact holds a place between two of its points, FLT_MAX
// where the place is beside the line between them.
static float BetweenTwo(m3Vec3 at, const m3Vec3 ends[2], const float separations[2])
{
    const float near = 0.005f;
    m3Vec3 way = m3Sub3(ends[1], ends[0]);
    float length2 = m3MaxF(m3Dot3(way, way), 1.0e-12f);
    float t = m3Dot3(m3Sub3(at, ends[0]), way) / length2;
    t = m3MinF(m3MaxF(t, 0.0f), 1.0f);
    m3Vec3 off = m3Sub3(at, m3Add3(ends[0], m3MulSV3(t, way)));
    return m3Dot3(off, off) < near * near ? separations[0] + t * (separations[1] - separations[0])
                                          : FLT_MAX;
}

// The same between three points, seen along the normal.
static float BetweenThree(m3Vec3 at, const m3Vec3 corners[3], const float separations[3],
                          m3Vec3 normal)
{
    float all =
        m3Dot3(m3Cross3(m3Sub3(corners[1], corners[0]), m3Sub3(corners[2], corners[0])), normal);
    if (m3AbsF(all) < 1.0e-9f)
    {
        return FLT_MAX;
    }
    float held = 0.0f;
    for (int32_t k = 0; k < 3; ++k)
    {
        m3Vec3 u = m3Sub3(corners[(k + 1) % 3], at);
        m3Vec3 v = m3Sub3(corners[(k + 2) % 3], at);
        float share = m3Dot3(m3Cross3(u, v), normal) / all;
        if (share < 0.0f)
        {
            return FLT_MAX;
        }
        held += share * separations[k];
    }
    return held;
}

// How far apart a contact lets a place of the body be, FLT_MAX where the place
// is not between its points: one that holds at its points holds all between
// them.
static float HeldAt(const Pair* pair, const m3Manifold* holder, m3Vec3 at)
{
    float least = FLT_MAX;
    int32_t count = holder->pointCount;
    for (int32_t i = 0; i < count; ++i)
    {
        for (int32_t j = i; j < count; ++j)
        {
            m3Vec3 p[3] = {OnBody(pair, &holder->points[i]), OnBody(pair, &holder->points[j])};
            float sep[3] = {holder->points[i].separation, holder->points[j].separation};
            least = m3MinF(least, BetweenTwo(at, p, sep));
            for (int32_t k = j + 1; k < count && j > i; ++k)
            {
                p[2] = OnBody(pair, &holder->points[k]);
                sep[2] = holder->points[k].separation;
                least = m3MinF(least, BetweenThree(at, p, sep, holder->normal));
            }
        }
    }
    return least;
}

// The holder in the direction of a contact, or -1.
static int32_t InDirection(const Pair* pair, m3Vec3 normal)
{
    int32_t best = -1;
    float most = M3_ONE_WAY;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        float along = m3Dot3(pair->holders[h].contact.normal, normal);
        if (along >= most)
        {
            most = along;
            best = h;
        }
    }
    return best;
}

// Whether a contact found after a time is held already: its points are between
// those of another one in its direction, which lets none come nearer.
M3_NODISCARD static bool IsHeld(const Pair* pair, const m3Manifold* contact, float t)
{
    const float behind = 0.001f;
    int32_t h = InDirection(pair, contact->normal);
    if (h < 0)
    {
        return false;
    }
    const m3Manifold* holder = &pair->holders[h].contact;
    for (int32_t k = 0; k < contact->pointCount; ++k)
    {
        m3ManifoldPoint p = AsNow(pair, &contact->points[k], holder->normal, t);
        if (HeldAt(pair, holder, OnBody(pair, &p)) > p.separation + behind)
        {
            return false;
        }
    }
    return true;
}

// Which of five points a contact can do without: one that is between the
// others, and else of the two nearest to each other the one further off. The
// far ends of a body stay.
static int32_t LeastNeeded(const Pair* pair, const m3Manifold* contact, const m3ManifoldPoint* all)
{
    const float behind = 0.001f;
    int32_t least = 0;
    float nearest = FLT_MAX;
    for (int32_t k = M3_MANIFOLD_MAX_POINTS; k >= 0; --k)
    {
        m3Manifold rest = *contact;
        for (int32_t o = 0; o < M3_MANIFOLD_MAX_POINTS; ++o)
        {
            rest.points[o] = all[o < k ? o : o + 1];
            m3Vec3 off = m3Sub3(OnBody(pair, &all[k]), OnBody(pair, &rest.points[o]));
            float apart = m3Dot3(off, off);
            if (apart < nearest)
            {
                nearest = apart;
                int32_t other = o < k ? o : o + 1;
                least = all[k].separation >= all[other].separation ? k : other;
            }
        }
        if (HeldAt(pair, &rest, OnBody(pair, &all[k])) <= all[k].separation + behind)
        {
            return k;
        }
    }
    return least;
}

static void PutPoint(const Pair* pair, m3Manifold* contact, const m3ManifoldPoint* point)
{
    if (contact->pointCount < M3_MANIFOLD_MAX_POINTS)
    {
        contact->points[contact->pointCount++] = *point;
        return;
    }
    m3ManifoldPoint all[M3_MANIFOLD_MAX_POINTS + 1];
    memcpy(all, contact->points, sizeof(contact->points));
    all[M3_MANIFOLD_MAX_POINTS] = *point;
    int32_t out = LeastNeeded(pair, contact, all);
    if (out < M3_MANIFOLD_MAX_POINTS)
    {
        contact->points[out] = *point;
    }
}

// Holds a contact found after a time: with the one in its direction, or in a
// place of its own.
static void Hold(Pair* pair, const m3Manifold* contact, float t)
{
    const float sameNormal = 1.0f - 1.0e-6f;
    int32_t h = InDirection(pair, contact->normal);
    if (h >= 0)
    {
        Holder* holder = &pair->holders[h];
        for (int32_t k = 0; k < contact->pointCount; ++k)
        {
            m3ManifoldPoint p = AsNow(pair, &contact->points[k], holder->contact.normal, t);
            int32_t same = SamePlace(pair, &holder->contact, &p);
            if (same < 0)
            {
                PutPoint(pair, &holder->contact, &p);
            }
            else
            {
                float* least = &holder->contact.points[same].separation;
                *least = m3MinF(*least, p.separation);
            }
        }
        holder->aside = false;
        return;
    }
    Holder holder = {*contact, -1, false};
    for (int32_t k = 0; k < contact->pointCount; ++k)
    {
        holder.contact.points[k] = AsNow(pair, &contact->points[k], contact->normal, t);
    }
    for (int32_t k = 0; k < pair->count; ++k)
    {
        // It did not turn. The little it did may matter to another holder.
        if (pair->turns[k] && m3Dot3(pair->old[k].normal, contact->normal) >= sameNormal &&
            InDirection(pair, pair->old[k].normal) < 0)
        {
            holder.contact = pair->old[k];
            holder.place = k;
        }
    }
    pair->holders[pair->held++] = holder;
}

// When the pair, on its way from a time, comes to a point that holds it, and
// how fast; FLT_MAX for never.
static float NextStop(const Pair* pair, float t, m3Vec3* normal, float* closing)
{
    const float slow = 1.0e-3f;
    float next = FLT_MAX;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        const m3Manifold* contact = &pair->holders[h].contact;
        for (int32_t k = 0; k < contact->pointCount && !pair->holders[h].aside; ++k)
        {
            const m3ManifoldPoint* p = &contact->points[k];
            float speed = -m3Dot3(WayOf(&pair->motions[0], &pair->motions[1], p), contact->normal);
            float apart = p->separation + PointGone(pair, p, contact->normal, t);
            float at = speed > slow ? t + m3MaxF(apart, 0.0f) / speed : FLT_MAX;
            if (at < next)
            {
                next = at;
                *normal = contact->normal;
                *closing = speed;
            }
        }
    }
    return next;
}

// Takes the pair on its way from one time to another. What holds it stops it,
// as a whole: how it turns then is left to the solver.
static void GoOn(Pair* pair, float from, float to)
{
    const m3World* world = pair->world;
    float inverse[2] = {world->bodies.invMass[pair->motions[0].body],
                        world->bodies.invMass[pair->motions[1].body]};
    float all = inverse[0] + inverse[1];
    if (all <= 0.0f)
    {
        return;
    }
    float t = from;
    for (int32_t stops = 0; stops < LOOKS; ++stops)
    {
        m3Vec3 normal = {0.0f, 0.0f, 0.0f};
        float closing = 0.0f;
        t = NextStop(pair, t, &normal, &closing);
        if (t >= to)
        {
            return;
        }
        for (int32_t k = 0; k < 2; ++k)
        {
            Motion* m = &pair->motions[k];
            float share = (k == 0 ? -closing : closing) * inverse[k] / all;
            m->gone = GoneAfter(m, t);
            m->since = t;
            m->v = m3Add3(m->v, m3MulSV3(share, normal));
        }
    }
}

// The contacts of the pair where its bodies are after a time.
static int32_t ContactsAfter(const Pair* pair, float t, m3Manifold ways[MAX_WAYS])
{
    m3FurtherList further = {&ways[1], 0, M3_SPECULATIVE_DISTANCE};
    MoveTo(pair->world, &pair->motions[0], t);
    MoveTo(pair->world, &pair->motions[1], t);
    ways[0] =
        m3CollidePair(pair->world, pair->shapes[0], pair->shapes[1], pair->many ? &further : NULL);
    return ways[0].pointCount > 0 ? 1 + further.count : 0;
}

// The nearest contact that is not held yet and has a place or joins one, or
// -1, and when the first of them meets its plane.
static int32_t NearestFree(const Pair* pair, const m3Manifold* ways, int32_t count, float t,
                           float* meets)
{
    int32_t nearest = -1;
    float least = FLT_MAX;
    *meets = FLT_MAX;
    for (int32_t w = 0; w < count; ++w)
    {
        bool place = pair->held < pair->room || InDirection(pair, ways[w].normal) >= 0;
        if (!place || IsHeld(pair, &ways[w], t))
        {
            continue;
        }
        float apart = LeastSeparation(&ways[w]);
        if (nearest < 0 || apart < least)
        {
            nearest = w;
            least = apart;
        }
        float aside;
        *meets = m3MinF(*meets, MeetsAt(&ways[w], &pair->motions[0], &pair->motions[1], &aside));
    }
    return nearest;
}

// Holds what is still apart when the step ends, the nearest first. What is not
// apart there is no contact to go by: the pair went on as if nothing had
// stopped it, and in the ground every side of it pushes.
static void HoldTheRest(Pair* pair)
{
    const float deep = 0.001f; // where the pair was stopped it touches
    m3Manifold ways[MAX_WAYS];
    int32_t found = ContactsAfter(pair, pair->dt, ways);
    for (int32_t w = 0; w < found; ++w)
    {
        if (LeastSeparation(&ways[w]) < -deep)
        {
            ways[w--] = ways[--found];
        }
    }
    float more;
    int32_t next = NearestFree(pair, ways, found, pair->dt, &more);
    while (next >= 0)
    {
        Hold(pair, &ways[next], pair->dt);
        ways[next] = ways[--found];
        next = NearestFree(pair, ways, found, pair->dt, &more);
    }
    bool left = false;
    for (int32_t w = 0; w < found && pair->room < MAX_WAYS; ++w)
    {
        left = left || !IsHeld(pair, &ways[w], pair->dt);
    }
    pair->world->contacts.furtherDropped += left ? 1 : 0; // the table is full
}

// Whether a contact is set aside for a face of its own ground. Where another
// ground has the face, that one holds the body, and this pair does not see it.
M3_NODISCARD static bool AnyForOwnFace(const Pair* pair)
{
    bool any = false;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        any = any || (pair->aside[k] && pair->ownFace[k]);
    }
    return any;
}

// An edge that is set aside because it is level with a face (contact_seams.c)
// must not let the body sink in: where the body would be deeper at the end of
// the step than it is and nothing else holds it, it is held after all, along
// the way out from there. A body that goes further than a contact reaches is
// left to the contacts of its next steps: it would be thrown up at an edge it
// meets at speed.
static void HoldTheSunken(Pair* pair)
{
    const float sinks = 0.001f;
    m3Vec3 way =
        m3Sub3(GoneAfter(&pair->motions[1], pair->dt), GoneAfter(&pair->motions[0], pair->dt));
    if (!AnyForOwnFace(pair) ||
        m3Dot3(way, way) > M3_SPECULATIVE_DISTANCE * M3_SPECULATIVE_DISTANCE)
    {
        return;
    }
    float now = 0.0f;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        now = m3MinF(now, LeastSeparation(&pair->old[k]));
    }
    Holder aside[MAX_WAYS];
    int32_t left = 0;
    int32_t kept = 0;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        Holder holder = pair->holders[h];
        if (holder.aside)
        {
            aside[left++] = holder;
        }
        else
        {
            pair->holders[kept++] = holder;
        }
    }
    pair->held = kept;
    m3Manifold ways[MAX_WAYS];
    int32_t found = ContactsAfter(pair, pair->dt, ways);
    for (int32_t w = 0; w < found; ++w)
    {
        if (LeastSeparation(&ways[w]) < now - sinks && !IsHeld(pair, &ways[w], pair->dt) &&
            (pair->held < pair->room || InDirection(pair, ways[w].normal) >= 0))
        {
            Hold(pair, &ways[w], pair->dt);
        }
    }
    for (int32_t a = 0; a < left; ++a)
    {
        if (pair->held < pair->room && InDirection(pair, aside[a].contact.normal) < 0)
        {
            pair->holders[pair->held++] = aside[a];
        }
    }
}

// Follows the pair from time t to where its shapes meet, plane by plane, until
// the step is over, or a pair of two convex shapes has its one contact. Shapes do not reach each
// other before they reach a plane between them, so no look goes past a touch but where a body
// turns. False where that happened: what is met after it is not known.
M3_NODISCARD static bool Follow(Pair* pair, float t)
{
    const float touch = 0.0002f; // closer than this they have met
    const float tooFar = 0.005f;
    m3Manifold ways[MAX_WAYS];
    int32_t found = ContactsAfter(pair, t, ways);
    int32_t look = 0;
    for (int32_t all = 0; all < LOOKS * pair->room && (pair->many || pair->held < pair->room);
         ++all)
    {
        float more;
        int32_t next = NearestFree(pair, ways, found, t, &more);
        float least = next >= 0 ? LeastSeparation(&ways[next]) : FLT_MAX;
        if (least < -tooFar)
        {
            return false; // it turned into the other on the way
        }
        // Bodies that graze each other come closer in ever shorter ways: what
        // the last look sees is near enough.
        if (least <= touch || (look == LOOKS - 1 && next >= 0))
        {
            Hold(pair, &ways[next], t);
            pair->met = true;
            ways[next] = ways[--found]; // one that is full may not have it
            look = 0;
            continue;
        }
        if (look == LOOKS - 1)
        {
            return false;
        }
        more = next >= 0 ? more : 0.25f * pair->dt;
        if (more >= pair->dt - t)
        {
            break;
        }
        GoOn(pair, t, t + more);
        t += more;
        look += 1;
        found = ContactsAfter(pair, t, ways);
    }
    GoOn(pair, t, pair->dt);
    return true;
}

// Whether a contact is with a face of one of its shapes, given the side. The
// middle of its points tells: a single one can lie on the face's border.
M3_NODISCARD static bool OnFace(const m3World* world, const m3Manifold* manifold, int32_t shape,
                                bool isA)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape)
    {
        return false;
    }
    m3Vec3 sum = {0.0f, 0.0f, 0.0f};
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        sum = m3Add3(sum, isA ? p->anchorA : p->anchorB);
    }
    int32_t body = world->shapes.shapeBody[shape];
    m3Transform xf = world->bodies.transforms[body];
    m3Vec3 center = m3RotateVec3(xf.q, world->bodies.localCenters[body]);
    m3Vec3 at = m3Add3(center, m3MulSV3(1.0f / (float)manifold->pointCount, sum));
    return m3HasFaceAt(world, shape, xf.p, at, isA ? manifold->normal : m3Neg3(manifold->normal));
}

// What the pair's points pushed in the last step stays with them, and the
// friction with the nearest direction, once.
static void CarryOver(const Pair* pair, m3Manifold* contact, bool spent[MAX_WAYS])
{
    int32_t nearest = -1;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        const m3Manifold* old = &pair->old[k];
        for (int32_t p = 0; p < contact->pointCount; ++p)
        {
            for (int32_t o = 0; o < old->pointCount; ++o)
            {
                if (old->points[o].id == contact->points[p].id &&
                    (contact->points[p].flags & 1u) == 0u)
                {
                    contact->points[p].normalImpulse = old->points[o].normalImpulse;
                    contact->points[p].flags =
                        (uint16_t)(contact->points[p].flags | (old->points[o].flags & 1u));
                }
            }
        }
        if (!spent[k] && (nearest < 0 || m3Dot3(old->normal, contact->normal) >
                                             m3Dot3(pair->old[nearest].normal, contact->normal)))
        {
            nearest = k;
        }
    }
    if (nearest >= 0)
    {
        spent[nearest] = true;
        contact->frictionImpulse = pair->old[nearest].frictionImpulse;
        contact->twistImpulse = pair->old[nearest].twistImpulse;
        contact->rollingImpulse = pair->old[nearest].rollingImpulse;
    }
}

// Where the way was lost, a contact that would have turned stays as it is, if
// there is a place and none in its direction.
static void KeepAsTheyAre(Pair* pair)
{
    for (int32_t k = 0; k < pair->count && pair->held < pair->room; ++k)
    {
        bool kept = !pair->turns[k] || InDirection(pair, pair->old[k].normal) >= 0;
        for (int32_t h = 0; h < pair->held; ++h)
        {
            kept = kept || pair->holders[h].place == k;
        }
        if (!kept)
        {
            pair->holders[pair->held++] = (Holder){pair->old[k], k, false};
        }
    }
}

// Orders what holds the pair: a contact it had stays at its place, one that is
// new goes to the first place that is free.
static void Arrange(Pair* pair)
{
    Holder* at[MAX_WAYS] = {NULL};
    bool spent[MAX_WAYS] = {false};
    for (int32_t h = 0; h < pair->held; ++h)
    {
        int32_t place = pair->holders[h].place;
        if (place >= 0)
        {
            at[place] = &pair->holders[h];
            spent[place] = true;
        }
    }
    for (int32_t h = 0; h < pair->held; ++h)
    {
        Holder* holder = &pair->holders[h];
        if (holder->place < 0)
        {
            int32_t place = 0;
            while (at[place] != NULL)
            {
                place += 1;
            }
            at[place] = holder;
            CarryOver(pair, &holder->contact, spent);
        }
    }
    Holder ordered[MAX_WAYS];
    int32_t count = 0;
    for (int32_t k = 0; k < MAX_WAYS; ++k)
    {
        if (at[k] != NULL)
        {
            ordered[count++] = *at[k];
        }
    }
    M3_ASSERT(count == pair->held);
    memcpy(pair->holders, ordered, (size_t)count * sizeof(Holder));
}

// Whether a contact would be met in this step and can turn until then, and
// when.
M3_NODISCARD static bool Turns(const Pair* pair, const m3Manifold* contact, float* meets)
{
    const float straight = 0.001f; // a way along the plane that turns nothing
    float aside;
    *meets = MeetsAt(contact, &pair->motions[0], &pair->motions[1], &aside);
    return *meets != 0.0f && *meets < pair->dt && pair->dt * aside >= straight &&
           !OnFace(pair->world, contact, pair->shapes[0], true) &&
           !OnFace(pair->world, contact, pair->shapes[1], false);
}

// Whether a contact of the pair is one to look ahead for, and when the first
// of them is met.
M3_NODISCARD static bool AnyTurns(Pair* pair, float* first)
{
    *first = FLT_MAX;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        float meets;
        pair->turns[k] = !pair->aside[k] && Turns(pair, &pair->old[k], &meets);
        *first = pair->turns[k] ? m3MinF(*first, meets) : *first;
    }
    return *first < FLT_MAX;
}

// Finds what holds the pair in this step, in the order of its places. There is
// always one, which can be set aside. False where that is what it had.
M3_NODISCARD static bool Look(Pair* pair)
{
    float first;
    bool turns = AnyTurns(pair, &first);
    pair->holders[0] = (Holder){pair->old[0], 0, pair->aside[0]};
    pair->held = 0;
    pair->met = false;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        if (!pair->turns[k])
        {
            pair->holders[pair->held++] = (Holder){pair->old[k], k, pair->aside[k]};
        }
    }
    bool known = true;
    if (turns)
    {
        GoOn(pair, 0.0f, first);
        known = Follow(pair, first);
    }
    else if (pair->many && AnyForOwnFace(pair))
    {
        GoOn(pair, 0.0f, pair->dt);
    }
    else
    {
        return false;
    }
    if (known && pair->many)
    {
        HoldTheSunken(pair);
    }
    if (known && turns && pair->many)
    {
        HoldTheRest(pair);
    }
    pair->world->bodies.transforms[pair->motions[0].body] = pair->motions[0].start;
    pair->world->bodies.transforms[pair->motions[1].body] = pair->motions[1].start;
    if (!known)
    {
        KeepAsTheyAre(pair);
    }
    if (pair->held == 0)
    {
        pair->holders[pair->held++] = (Holder){pair->old[0], 0, true}; // it passes
    }
    Arrange(pair);
    return true;
}

enum
{
    k_forOwnFace = 2
};

// The step's list and the table of further contacts, as they are written anew
// pair by pair. The old further contacts are read from a copy.
typedef struct Rewrite
{
    m3World* world;
    m3ContactConstraint* constraints;
    int32_t pairs; // of the list's contacts, the pairs' own
    int32_t listed;
    const uint64_t* keys;
    const m3Manifold* manifolds;
    const uint8_t* aside; // 0, 1 or k_forOwnFace
    int32_t old;
    int32_t from; // the next of them
    int32_t to;   // where the next one is written
    float dt;
    float h;
} Rewrite;

// Reads the contacts of a pair, whose own is at a place of the list, and what
// it needs to look ahead.
static void ReadPair(Rewrite* r, int32_t at, Pair* pair)
{
    m3World* world = r->world;
    const m3Contacts* contacts = &world->contacts;
    int32_t index = r->constraints[at].manifoldIndex;
    uint64_t key = contacts->pairKeys[index];
    pair->world = world;
    pair->shapes[0] = (int32_t)(key >> 32);
    pair->shapes[1] = (int32_t)(key & 0xFFFFFFFFu);
    pair->old[0] = contacts->manifolds[index];
    pair->aside[0] = r->constraints[at].aside;
    pair->ownFace[0] = r->constraints[at].ownFace;
    pair->count = 1;
    for (; r->from < r->old && r->keys[r->from] == key; ++r->from)
    {
        pair->old[pair->count] = r->manifolds[r->from];
        pair->aside[pair->count] = r->aside[r->from] != 0;
        pair->ownFace[pair->count++] = r->aside[r->from] == k_forOwnFace;
    }
    const uint8_t* types = world->shapes.shapeType;
    pair->room = 1;
    pair->many = m3ManyPieces(types[pair->shapes[0]]) || m3ManyPieces(types[pair->shapes[1]]);
    if (pair->many)
    {
        // The later pairs keep the room for what they have.
        int32_t left = m3FurtherRoom(contacts, contacts->pairCount) - r->to - (r->old - r->from);
        pair->room += left < M3_MAX_FURTHER ? left : M3_MAX_FURTHER;
    }
    // The relax pass follows the last substep's move and looks one substep
    // further, so a contact pushes that long before its shapes meet.
    pair->dt = r->dt + r->h;
    pair->motions[0] = MotionOf(world, world->shapes.shapeBody[pair->shapes[0]], pair->dt, r->h);
    pair->motions[1] = MotionOf(world, world->shapes.shapeBody[pair->shapes[1]], pair->dt, r->h);
}

static void WritePair(Rewrite* r, int32_t at, const Pair* pair)
{
    m3Contacts* contacts = &r->world->contacts;
    int32_t index = r->constraints[at].manifoldIndex;
    uint16_t leftOut = (uint16_t)(pair->old[0].points[0].flags & M3_WAYS_LEFT_OUT);
    contacts->manifolds[index] = pair->holders[0].contact;
    contacts->manifolds[index].points[0].flags =
        (uint16_t)(contacts->manifolds[index].points[0].flags | leftOut);
    r->constraints[at].aside = pair->holders[0].aside;
    for (int32_t h = 1; h < pair->held; ++h)
    {
        contacts->furtherKeys[r->to] = contacts->pairKeys[index];
        contacts->furtherManifolds[r->to] = pair->holders[h].contact;
        r->constraints[r->listed].manifoldIndex = contacts->pairCount + r->to;
        r->constraints[r->listed++].aside = pair->holders[h].aside;
        r->to += 1;
    }
}

// Moves the further contacts of the pairs before a key, which are not in the
// list, to where they are now.
static void PassOver(Rewrite* r, uint64_t key)
{
    m3Contacts* contacts = &r->world->contacts;
    for (; r->from < r->old && r->keys[r->from] < key; ++r->from)
    {
        contacts->furtherKeys[r->to] = r->keys[r->from];
        contacts->furtherManifolds[r->to++] = r->manifolds[r->from];
    }
}

// Copies the further contacts and what the list says of them. False on a short
// scratch, which the world's sizing rules out.
M3_NODISCARD static bool CopyFurther(Rewrite* r, int32_t count)
{
    const m3Contacts* contacts = &r->world->contacts;
    m3Stack* scratch = &r->world->scratch;
    int32_t old = contacts->furtherCount;
    int32_t room = old > 0 ? old : 1;
    uint64_t* keys = (uint64_t*)m3StackAlloc(scratch, room * (int32_t)sizeof(uint64_t));
    m3Manifold* manifolds = (m3Manifold*)m3StackAlloc(scratch, room * (int32_t)sizeof(m3Manifold));
    uint8_t* aside = (uint8_t*)m3StackAlloc(scratch, room);
    if (keys == NULL || manifolds == NULL || aside == NULL)
    {
        return false;
    }
    memset(aside, 0, (size_t)room);
    if (old > 0)
    {
        memcpy(keys, contacts->furtherKeys, (size_t)old * sizeof(uint64_t));
        memcpy(manifolds, contacts->furtherManifolds, (size_t)old * sizeof(m3Manifold));
    }
    for (int32_t i = r->pairs; i < count; ++i)
    {
        aside[r->constraints[i].manifoldIndex - contacts->pairCount] =
            r->constraints[i].aside ? (r->constraints[i].ownFace ? k_forOwnFace : 1) : 0;
    }
    r->keys = keys;
    r->manifolds = manifolds;
    r->aside = aside;
    r->old = old;
    return true;
}

int32_t m3LookAhead(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt,
                    float h)
{
    int32_t top = world->scratch.top;
    Rewrite r = {.world = world, .constraints = constraints, .dt = dt, .h = h};
    while (r.pairs < count && constraints[r.pairs].manifoldIndex < world->contacts.pairCount)
    {
        r.pairs += 1;
    }
    r.listed = r.pairs;
    if (!CopyFurther(&r, count))
    {
        return -1;
    }
    for (int32_t i = 0; i < r.pairs; ++i)
    {
        PassOver(&r, world->contacts.pairKeys[constraints[i].manifoldIndex]);
        Pair pair;
        ReadPair(&r, i, &pair);
        if (Look(&pair) || pair.count > 1)
        {
            WritePair(&r, i, &pair);
        }
    }
    PassOver(&r, UINT64_MAX);
    m3FurtherClear(world, r.to, r.old);
    world->contacts.furtherCount = r.to;
    world->scratch.top = top; // the copy is spent
    return r.listed;
}
