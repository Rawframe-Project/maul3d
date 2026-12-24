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
// within the step, is asked for anew where the two will be when they meet. If
// they pass each other, the solver leaves it out, and the sweep still holds
// the body.
//
// It is the pair that looks ahead, not each of its contacts: its motion is
// followed once, and what it meets is split into directions as the narrow phase
// does it, one for each and the nearer first. So whatever is met is held, by a
// contact of its own or by one in its direction that is at least as near, and
// the old directions of the contacts that turned count for nothing.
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

// How often a contact is asked for on the way.
#define LOOKS 8

// A body's motion in the step, with the mean of what gravity adds to it over
// the substeps: each moves the body at the speed it ends with.
typedef struct Motion
{
    int32_t body;
    m3Transform start;
    m3Vec3 v;
    m3Vec3 w;
} Motion;

static Motion MotionOf(const m3World* world, int32_t body, float dt, float h)
{
    Motion m = {body, world->bodies.transforms[body], world->bodies.linearVelocities[body],
                world->bodies.angularVelocities[body]};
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

// Puts a body where it is after a time, turned about its center of mass.
static void MoveTo(m3World* world, const Motion* m, float t)
{
    m3Vec3 center = world->bodies.localCenters[m->body];
    m3Quat q = m3IntegrateRotation(m->start.q, m3MulSV3(t, m->w));
    m3Vec3 from = m3RotateVec3(m->start.q, center);
    m3Vec3 to = m3RotateVec3(q, center);
    m3Transform xf = {{m->start.p.x + (double)(from.x - to.x) + (double)(t * m->v.x),
                       m->start.p.y + (double)(from.y - to.y) + (double)(t * m->v.y),
                       m->start.p.z + (double)(from.z - to.z) + (double)(t * m->v.z)},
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
// met on the way.
typedef struct Holder
{
    m3Manifold contact;
    int32_t place;
} Holder;

// A pair that looks ahead. Its places are the constraints of its contacts.
typedef struct Pair
{
    m3World* world;
    int32_t shapes[2];
    Motion motions[2];
    float dt;
    m3ContactConstraint* places[MAX_WAYS];
    m3Manifold old[MAX_WAYS];
    bool turns[MAX_WAYS];
    int32_t count;
    Holder holders[MAX_WAYS];
    int32_t held;
    int32_t met; // of the holders, those that were met on the way
} Pair;

// How far apart a contact is after a time.
static float SeparationAfter(const Pair* pair, const m3Manifold* contact, float t)
{
    float least = FLT_MAX;
    for (int32_t k = 0; k < contact->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &contact->points[k];
        m3Vec3 way = WayOf(&pair->motions[0], &pair->motions[1], p);
        least = m3MinF(least, p->separation + t * m3Dot3(way, contact->normal));
    }
    return least;
}

// Whether a contact found after a time is held by another one in its
// direction. One that is further off holds it too as long as it is near: it
// is that which carries now, and its points are those of now.
M3_NODISCARD static bool IsHeld(const Pair* pair, const m3Manifold* contact, float t)
{
    const float behind = 0.001f;
    float apart = LeastSeparation(contact) + behind;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        const m3Manifold* holder = &pair->holders[h].contact;
        if (m3Dot3(holder->normal, contact->normal) >= M3_ONE_WAY &&
            SeparationAfter(pair, holder, t) <= apart)
        {
            return true;
        }
    }
    return false;
}

// Takes a contact that is met after a time in place of those in its direction,
// which are all further off. It is as far apart as it is now along its way.
static void Hold(Pair* pair, const m3Manifold* contact, float t)
{
    const float sameNormal = 1.0f - 1.0e-6f;
    int32_t kept = 0;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        if (m3Dot3(pair->holders[h].contact.normal, contact->normal) < M3_ONE_WAY)
        {
            pair->holders[kept++] = pair->holders[h];
        }
    }
    pair->held = kept;
    Holder holder = {*contact, -1};
    for (int32_t k = 0; k < contact->pointCount; ++k)
    {
        m3ManifoldPoint* p = &holder.contact.points[k];
        p->separation -=
            t * m3Dot3(WayOf(&pair->motions[0], &pair->motions[1], p), contact->normal);
    }
    for (int32_t k = 0; k < pair->count; ++k)
    {
        if (pair->turns[k] && m3Dot3(pair->old[k].normal, contact->normal) >= sameNormal)
        {
            holder.contact = pair->old[k]; // it did not turn
            holder.place = k;
        }
    }
    pair->holders[pair->held++] = holder;
    pair->met += 1;
}

// The contacts of the pair where its bodies are after a time. A pair with one
// place has the deepest one.
static int32_t ContactsAfter(const Pair* pair, float t, m3Manifold ways[MAX_WAYS])
{
    m3FurtherList further = {&ways[1], 0, M3_SPECULATIVE_DISTANCE};
    MoveTo(pair->world, &pair->motions[0], t);
    MoveTo(pair->world, &pair->motions[1], t);
    ways[0] = m3CollidePair(pair->world, pair->shapes[0], pair->shapes[1],
                            pair->count > 1 ? &further : NULL);
    return ways[0].pointCount > 0 ? 1 + further.count : 0;
}

// Of the contacts that nothing holds yet the nearest, or -1, and when the
// first of them meets its plane.
static int32_t NearestFree(const Pair* pair, const m3Manifold* ways, int32_t count, float t,
                           float* meets)
{
    int32_t nearest = -1;
    float least = FLT_MAX;
    *meets = FLT_MAX;
    for (int32_t w = 0; w < count; ++w)
    {
        if (IsHeld(pair, &ways[w], t))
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

// Follows the pair from time t to where its shapes meet, plane by plane, until
// it has no place left or the step is over. Shapes do not reach each other
// before they reach a plane between them, so no look goes past a touch but
// where a body turns. False where that happened: what is met after it is not
// known.
M3_NODISCARD static bool Follow(Pair* pair, float t)
{
    const float touch = 0.0002f; // closer than this they have met
    const float tooFar = 0.005f;
    m3Manifold ways[MAX_WAYS];
    int32_t found = ContactsAfter(pair, t, ways);
    int32_t look = 0;
    for (int32_t all = 0; all < LOOKS * pair->count && pair->held < pair->count; ++all)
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
            return true;
        }
        t += more;
        look += 1;
        found = ContactsAfter(pair, t, ways);
    }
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
    for (int32_t k = 0; k < pair->count && pair->held < pair->count; ++k)
    {
        bool apart = pair->turns[k];
        for (int32_t h = 0; h < pair->held; ++h)
        {
            const Holder* holder = &pair->holders[h];
            apart = apart && holder->place != k &&
                    m3Dot3(holder->contact.normal, pair->old[k].normal) < M3_ONE_WAY;
        }
        if (apart)
        {
            pair->holders[pair->held++] = (Holder){pair->old[k], k};
        }
    }
}

// The pair's first place is never empty: where nothing else goes there, a
// further contact moves up.
static void FillFirst(Pair* pair)
{
    Holder* lowest = NULL;
    for (int32_t h = 0; h < pair->held; ++h)
    {
        Holder* holder = &pair->holders[h];
        if (holder->place <= 0)
        {
            return;
        }
        lowest = lowest == NULL || holder->place < lowest->place ? holder : lowest;
    }
    if (lowest != NULL)
    {
        *m3ContactManifold(pair->world, pair->places[0]->manifoldIndex) = lowest->contact;
        pair->places[0]->aside = pair->places[lowest->place]->aside;
        lowest->place = 0;
    }
}

// Writes what holds the pair into its places, first to last. A place that is
// left over is a further contact's, and has no points from here on.
static void PutBack(Pair* pair)
{
    FillFirst(pair);
    bool taken[MAX_WAYS] = {false};
    bool spent[MAX_WAYS] = {false};
    for (int32_t h = 0; h < pair->held; ++h)
    {
        int32_t place = pair->holders[h].place;
        if (place >= 0)
        {
            taken[place] = true;
            spent[place] = true;
        }
    }
    for (int32_t h = 0; h < pair->held; ++h)
    {
        Holder* holder = &pair->holders[h];
        if (holder->place >= 0)
        {
            continue;
        }
        int32_t place = 0;
        while (taken[place])
        {
            place += 1;
        }
        taken[place] = true;
        CarryOver(pair, &holder->contact, spent);
        *m3ContactManifold(pair->world, pair->places[place]->manifoldIndex) = holder->contact;
        pair->places[place]->aside = false;
    }
    for (int32_t k = 0; k < pair->count; ++k)
    {
        if (!taken[k])
        {
            m3ContactManifold(pair->world, pair->places[k]->manifoldIndex)->pointCount = 0;
        }
    }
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

// True if contacts of the pair are left without points.
M3_NODISCARD static bool Look(Pair* pair)
{
    float first = FLT_MAX;
    pair->held = 0;
    pair->met = 0;
    for (int32_t k = 0; k < pair->count; ++k)
    {
        float meets;
        const m3Manifold* now = m3ContactManifold(pair->world, pair->places[k]->manifoldIndex);
        pair->turns[k] = !pair->places[k]->aside && Turns(pair, now, &meets);
        first = pair->turns[k] ? m3MinF(first, meets) : first;
    }
    if (first == FLT_MAX)
    {
        return false;
    }
    for (int32_t k = 0; k < pair->count; ++k)
    {
        pair->old[k] = *m3ContactManifold(pair->world, pair->places[k]->manifoldIndex);
        if (!pair->turns[k])
        {
            pair->holders[pair->held++] = (Holder){pair->old[k], k};
        }
    }
    bool known = Follow(pair, first);
    pair->world->bodies.transforms[pair->motions[0].body] = pair->motions[0].start;
    pair->world->bodies.transforms[pair->motions[1].body] = pair->motions[1].start;
    if (pair->met == 0)
    {
        // It passes, or nothing is known of it.
        for (int32_t k = 0; k < pair->count; ++k)
        {
            pair->places[k]->aside = pair->places[k]->aside || (known && pair->turns[k]);
        }
        return false;
    }
    if (!known)
    {
        KeepAsTheyAre(pair);
    }
    int32_t held = pair->held;
    PutBack(pair);
    return held < pair->count;
}

// Takes the further contacts without points out of the world's table and out
// of the list, whose further ones begin at a place. Returns the list's length.
static int32_t TakeOut(m3World* world, m3ContactConstraint* constraints, int32_t from,
                       int32_t count)
{
    m3Contacts* contacts = &world->contacts;
    int32_t before = contacts->furtherCount;
    int32_t kept = 0;
    int32_t listed = from;
    for (int32_t i = 0; i < before; ++i)
    {
        bool stays = contacts->furtherManifolds[i].pointCount > 0;
        if (from < count && constraints[from].manifoldIndex == contacts->pairCount + i)
        {
            if (stays)
            {
                constraints[listed].aside = constraints[from].aside;
                constraints[listed++].manifoldIndex = contacts->pairCount + kept;
            }
            from += 1;
        }
        if (stays)
        {
            contacts->furtherKeys[kept] = contacts->furtherKeys[i];
            contacts->furtherManifolds[kept++] = contacts->furtherManifolds[i];
        }
    }
    contacts->furtherCount = kept;
    m3FurtherClear(world, kept, before);
    return listed;
}

int32_t m3LookAhead(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt,
                    float h)
{
    int32_t pairs = 0;
    while (pairs < count && constraints[pairs].manifoldIndex < world->contacts.pairCount)
    {
        pairs += 1;
    }
    bool left = false;
    int32_t further = pairs; // both lists ascend by pair
    for (int32_t i = 0; i < pairs; ++i)
    {
        uint64_t key = m3ContactKey(world, constraints[i].manifoldIndex);
        Pair pair;
        pair.places[0] = &constraints[i];
        pair.count = 1;
        for (; further < count && m3ContactKey(world, constraints[further].manifoldIndex) == key;
             ++further)
        {
            pair.places[pair.count++] = &constraints[further];
        }
        if (pair.count == 1 && constraints[i].aside)
        {
            continue;
        }
        pair.world = world;
        pair.shapes[0] = (int32_t)(key >> 32);
        pair.shapes[1] = (int32_t)(key & 0xFFFFFFFFu);
        // The relax pass follows the last substep's move and looks one substep
        // further, so a contact pushes that long before its shapes meet.
        pair.dt = dt + h;
        pair.motions[0] = MotionOf(world, world->shapes.shapeBody[pair.shapes[0]], pair.dt, h);
        pair.motions[1] = MotionOf(world, world->shapes.shapeBody[pair.shapes[1]], pair.dt, h);
        left = Look(&pair) || left;
    }
    return left ? TakeOut(world, constraints, pairs, count) : count;
}
