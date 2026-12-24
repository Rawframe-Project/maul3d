// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The character controller core: collide-and-slide over the engine's own
// convex casts. The character owns a kinematic capsule body of no velocity:
// the solver never moves it, dynamics collide with it, and every move is a
// journaled command that replays and rolls back like any other mutation.

#include "maul3d/character.h"

#include "body.h"
#include "broad_phase.h"
#include "character.h"
#include "fpenv.h"
#include "journal.h"
#include "misuse.h"
#include "mover.h"
#include "query.h"
#include "raycast.h"
#include "shape.h"
#include "solver_math.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

#define M3_CHARACTER_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3CharacterDef) << 8) ^ 7))
#define M3_CHARACTER_SLIDE_ITERATIONS 4

m3CharacterDef m3DefaultCharacterDef(void)
{
    m3CharacterDef def;
    memset(&def, 0, sizeof(def));
    def.radius = 0.4f;
    def.halfHeight = 0.5f;
    def.maxSlopeAngle = 0.8f; // ~46 degrees
    def.snapDistance = 0.3f;
    def.skin = 0.02f;
    def.stepHeight = 0.35f;
    def.mass = 80.0f;
    def.pushMaxMassRatio = 2.0f;
    def.internalValue = M3_CHARACTER_COOKIE;
    return def;
}

int32_t m3CharacterSlot(const m3World* world, m3CharacterId characterId)
{
    int32_t index = characterId.index1 - 1;
    if (world == NULL || !m3IdPoolValid(&world->characters.charPool, index, characterId.generation))
    {
        return -1;
    }
    return index;
}

bool m3CharacterMoveValid(m3Vec3 translation)
{
    return m3WithinV3(translation, M3_CAST_LIMIT);
}

int32_t m3CreateCharacterInternal(m3World* world, const m3CharacterDef* def)
{
    // Input checks live here because replay hands this function raw
    // journal bytes: a flipped radius or slope byte must be refused
    // instead of minting a NaN capsule.
    // The capsule is bounded like any capsule shape; the walker's own mass
    // and push ratio are bounded like a body's.
    // A slope past 1.5 rad is no slope a walker can stand on, so it is
    // invalid rather than past a bound.
    m3Result result = m3CheckValid(
        m3FiniteF(def->maxSlopeAngle) && def->maxSlopeAngle > 0.0f && def->maxSlopeAngle <= 1.5f &&
        m3FiniteF(def->snapDistance) && def->snapDistance >= 0.0f && m3FiniteF(def->skin) &&
        def->skin > 0.0f && m3FiniteF(def->stepHeight) && def->stepHeight >= 0.0f);
    result = m3BothChecks(result, m3CheckPosition(def->position));
    result = m3BothChecks(result, m3CheckPositive(def->radius, M3_LOCAL_LIMIT));
    result = m3BothChecks(result, m3CheckNonNegative(def->halfHeight, M3_LOCAL_LIMIT));
    result = m3BothChecks(result, m3CheckPositive(def->mass, M3_MASS_LIMIT));
    result = m3BothChecks(result, m3CheckAtLeast(def->mass, M3_MIN_MASS));
    result = m3BothChecks(result, m3CheckNonNegative(def->pushMaxMassRatio, M3_RATIO_LIMIT));
    if (result != m3_success)
    {
        return (int32_t)result;
    }
    // A character takes a slot, a body and a shape. Room for all three is
    // checked first: a refused create is not journaled, so it must not
    // take and free a slot and move the generations.
    if (!m3IdPoolHasRoom(&world->characters.charPool) ||
        !m3IdPoolHasRoom(&world->bodies.bodyPool) || !m3IdPoolHasRoom(&world->shapes.shapePool))
    {
        return M3_CREATE_FULL;
    }
    int32_t slot = m3IdPoolAlloc(&world->characters.charPool);
    // The slot is live from here, but owns no body until its capsule is on
    // one: a stale body slot would refuse the capsule's create.
    world->characters.charBody[slot] = -1;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_kinematicBody;
    bd.position = def->position;
    int32_t body = m3CreateBodyInternal(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeGeom geom;
    memset(&geom, 0, sizeof(geom));
    geom.v = (m3Vec3){0.0f, def->halfHeight, 0.0f};
    geom.v2 = (m3Vec3){0.0f, -def->halfHeight, 0.0f};
    geom.s = def->radius;
    int32_t shape = m3CreateShapeInternal(world, body, (uint8_t)m3_capsuleShape, &geom, &sd,
                                          &(m3ShapeContent){NULL, NULL, NULL, NULL});
    if (shape < 0)
    {
        // Unreachable while the tree holds two nodes per shape slot.
        m3DestroyBodyInternal(world, body, true);
        m3IdPoolFree(&world->characters.charPool, slot);
        return M3_CREATE_FULL;
    }
    world->characters.charBody[slot] = body;
    world->characters.charRadius[slot] = def->radius;
    world->characters.charHalfHeight[slot] = def->halfHeight;
    world->characters.charCosSlope[slot] = m3ComputeCosSin(def->maxSlopeAngle).c;
    world->characters.charSnap[slot] = def->snapDistance;
    world->characters.charSkin[slot] = def->skin;
    world->characters.charStepHeight[slot] = def->stepHeight;
    world->characters.charMass[slot] = def->mass;
    world->characters.charPushMax[slot] = def->pushMaxMassRatio;
    world->characters.charGrounded[slot] = 0;
    world->characters.charGroundNormal[slot] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->characters.charGroundBody[slot] = -1;
    world->characters.charGroundGen[slot] = 0;
    return slot;
}

void m3DestroyCharacterInternal(m3World* world, int32_t slot)
{
    int32_t body = world->characters.charBody[slot];
    if (body >= 0 && world->bodies.bodyPool.alive[body] != 0)
    {
        m3DestroyBodyInternal(world, body, true);
    }
    world->characters.charBody[slot] = -1;
    world->characters.charRadius[slot] = 0.0f;
    world->characters.charHalfHeight[slot] = 0.0f;
    world->characters.charCosSlope[slot] = 0.0f;
    world->characters.charSnap[slot] = 0.0f;
    world->characters.charSkin[slot] = 0.0f;
    world->characters.charStepHeight[slot] = 0.0f;
    world->characters.charMass[slot] = 0.0f;
    world->characters.charPushMax[slot] = 0.0f;
    world->characters.charGrounded[slot] = 0;
    world->characters.charGroundNormal[slot] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->characters.charGroundBody[slot] = -1;
    world->characters.charGroundGen[slot] = 0;
    m3IdPoolFree(&world->characters.charPool, slot);
}

// How deep in a surface a cast may stop.
static const float s_castDepth = 0.005f;

// How far before a cast's hit a move ends: a skin, and for a skin thinner
// than two of those depths enough to end outside the surface.
static float CastSkin(const m3World* world, int32_t slot)
{
    float skin = world->characters.charSkin[slot];
    return m3MaxF(skin, m3MinF(skin, s_castDepth) + s_castDepth);
}

// The nearest thing below a place, but for sensors and the character's own
// capsule.
static m3CastResult RayDown(m3World* world, int32_t slot, m3Pos3 from, float depth)
{
    return m3RayClosestExcept(world, from, (m3Vec3){0.0f, -depth, 0.0f},
                              world->characters.charBody[slot]);
}

// The floor under the axis, by a ray. A capsule cast that lands on a stair's
// edge has the edge's normal, which reads as a wall.
M3_NODISCARD static bool WalkableBelow(m3World* world, int32_t slot, m3Pos3 center, float reach,
                                       m3CastResult* outHit)
{
    float depth = world->characters.charHalfHeight[slot] + world->characters.charRadius[slot] +
                  reach + world->characters.charSkin[slot];
    m3CastResult hit = RayDown(world, slot, center, depth);
    if (hit.hit && hit.normal.y >= world->characters.charCosSlope[slot])
    {
        *outHit = hit;
        return true;
    }
    return false;
}

// Grounding is recorded WITH the body under the surface: the
// carry pass ferries riders by that body's step motion, and the
// generation guards against a recycled slot impersonating a floor.
static void RecordGround(m3World* world, int32_t slot, const m3CastResult* hit)
{
    int32_t shape = hit->shapeId.index1 - 1;
    int32_t under = world->shapes.shapeBody[shape];
    world->characters.charGrounded[slot] = 1;
    world->characters.charGroundNormal[slot] = hit->normal;
    world->characters.charGroundBody[slot] = under;
    world->characters.charGroundGen[slot] = world->bodies.bodyPool.generations[under];
}

static void ClearGround(m3World* world, int32_t slot)
{
    world->characters.charGrounded[slot] = 0;
    world->characters.charGroundNormal[slot] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->characters.charGroundBody[slot] = -1;
    world->characters.charGroundGen[slot] = 0;
}

// One capsule cast from the character's center, excluding its own
// body (the internal caster's ignore hook exists for exactly this).
static m3CastResult CharacterCast(m3World* world, int32_t slot, m3Pos3 center, m3Vec3 translation)
{
    m3Vec3 points[2] = {{0.0f, world->characters.charHalfHeight[slot], 0.0f},
                        {0.0f, -world->characters.charHalfHeight[slot], 0.0f}};
    return m3CastConvexClosestEx(world, center, points, 2, world->characters.charRadius[slot],
                                 translation, world->characters.charBody[slot]);
}

// Casts a move of length len a little further than it goes, and tells how
// much of it is free: a skin is left off the surface it meets. The skin is
// measured off the surface, as along the way a flat angle would leave next
// to none, so a surface can stop a move that ends short of it.
static float FreeWay(m3World* world, int32_t slot, m3Pos3 pos, m3Vec3 way, float len,
                     m3CastResult* hit)
{
    float skin = CastSkin(world, slot);
    float reach = len + 10.0f * skin;
    *hit = CharacterCast(world, slot, pos, m3MulSV3(reach / len, way));
    if (!hit->hit)
    {
        return len;
    }
    float into = -m3Dot3(way, hit->normal) / len;
    float free = into > 0.0f ? hit->fraction * reach - skin / into : 0.0f;
    hit->hit = free < len;
    return m3ClampF(free, 0.0f, len);
}

// The floor at the place nearest the lower end of a capsule at center, gap
// away along the normal n: asked for from above, just past that place, on the far side
// of an edge the round end may lie on, so neither the low ground before a
// wall nor a steep face counts. False for none it can stand on.
M3_NODISCARD static bool FloorPast(m3World* world, int32_t slot, m3Pos3 center, m3Vec3 n, float gap,
                                   m3CastResult* floor)
{
    float skin = world->characters.charSkin[slot];
    float reach = world->characters.charRadius[slot] + gap;
    float lean = sqrtf(n.x * n.x + n.z * n.z);
    float past = lean > 0.05f ? 0.25f * skin / lean : 0.0f;
    double low = center.y - (double)world->characters.charHalfHeight[slot];
    m3Pos3 above = {center.x - (double)((past + reach) * n.x),
                    low + (double)(skin + s_castDepth - reach * n.y),
                    center.z - (double)((past + reach) * n.z)};
    *floor = RayDown(world, slot, above, 2.0f * skin + s_castDepth);
    return floor->hit && floor->normal.y >= world->characters.charCosSlope[slot];
}

// The floor the capsule comes to stand on when let down from center by at
// most reach.
M3_NODISCARD static bool FloorTouched(m3World* world, int32_t slot, m3Pos3 center, float reach,
                                      m3CastResult* floor)
{
    m3CastResult land = CharacterCast(world, slot, center, (m3Vec3){0.0f, -reach, 0.0f});
    // The cast's point is where the capsule's center stops.
    return land.hit && FloorPast(world, slot, land.point, land.normal, 0.0f, floor);
}

// Whether a step from pos may end on floor: above the ground under the axis,
// or it would be no step, and at most stepHeight above the floor the capsule
// stands on now, so no row of moves gains more than one step from any floor.
M3_NODISCARD static bool StepReaches(m3World* world, int32_t slot, m3Pos3 pos,
                                     const m3CastResult* floor)
{
    float skin = world->characters.charSkin[slot];
    float stepHeight = world->characters.charStepHeight[slot];
    double under = pos.y - (double)(world->characters.charHalfHeight[slot] +
                                    world->characters.charRadius[slot] + skin);
    double stood = under;
    m3CastResult hit;
    if (FloorTouched(world, slot, pos, 2.0f * (skin + s_castDepth), &hit))
    {
        stood = hit.point.y;
    }
    if (WalkableBelow(world, slot, pos, stepHeight, &hit))
    {
        under = hit.point.y;
    }
    double slack = 0.05 * (double)skin;
    return floor->point.y > under + slack && floor->point.y <= stood + (double)stepHeight + slack;
}

// How much of the way back off a surface at gap there is room for: all of
// it, or between two surfaces nearer than two skins the part that makes both
// gaps alike. It never leads into the second one, where a later move would
// begin and every cast end at once. No way is longer than half the way to
// the axis, so the second surface cannot come to lie behind it.
static float RoomBack(const m3World* world, m3MoverProbe probe, m3Vec3 back, float gap)
{
    enum
    {
        HALVINGS = 6
    };
    m3Pos3 from = probe.center;
    float lost = probe.skin - gap;
    float most = m3MinF(1.0f, 0.5f * (probe.radius + gap) / m3Length3(back));
    float room = 0.0f;
    float share = most;
    probe.toward = back;
    probe.dynamicWalls = true; // a cast begins in one as in any other
    for (int32_t k = 0; k <= HALVINGS && room < most; ++k)
    {
        probe.center =
            (m3Pos3){from.x + (double)(share * back.x), from.y + (double)(share * back.y),
                     from.z + (double)(share * back.z)};
        m3MoverPlane other;
        bool free = !m3TightestMoverPlane(world, &probe, &other) ||
                    other.separation >= m3MaxF(gap + share * lost, 0.0f);
        room = free ? share : room;
        share = room + most / (float)(2 << k);
    }
    return room;
}

// Whether the surface near a capsule at pos is the edge of a tread it may
// step on.
M3_NODISCARD static bool OnTreadEdge(m3World* world, int32_t slot, m3Pos3 pos,
                                     const m3MoverPlane* near)
{
    m3CastResult floor;
    return FloorPast(world, slot, pos, near->normal, near->separation, &floor) &&
           StepReaches(world, slot, pos, &floor);
}

// Gives back the skin a move took: a move that ends just short of a surface
// meets nothing, and without its skin a later one would begin on the
// surface, where every cast ends at once. Off a floor the way back is up
// and off a wall sideways, so that no wall is climbed. A character on a
// step's edge stands above it, and is not sent back off it, nor is one that climbs it. One that
// something came into, deeper than a move ends, stays where it is.
static m3Pos3 KeepSkin(m3World* world, int32_t slot, m3Pos3 pos, bool stepped)
{
    m3MoverProbe probe = {.halfHeight = world->characters.charHalfHeight[slot],
                          .radius = world->characters.charRadius[slot],
                          .skin = world->characters.charSkin[slot],
                          .cosSlope = world->characters.charCosSlope[slot],
                          .ignoreBody = world->characters.charBody[slot]};
    for (int32_t round = 0; round < M3_CHARACTER_SLIDE_ITERATIONS; ++round)
    {
        probe.center = pos;
        m3MoverPlane near;
        if (!m3TightestMoverPlane(world, &probe, &near))
        {
            break;
        }
        float lost = probe.skin - near.separation;
        m3Vec3 n = near.normal;
        if (lost <= 0.01f * probe.skin || near.separation < -s_castDepth ||
            (n.y > 0.0f && n.y < probe.cosSlope &&
             (stepped || OnTreadEdge(world, slot, pos, &near))))
        {
            break;
        }
        float level = sqrtf(n.x * n.x + n.z * n.z);
        m3Vec3 back = m3MulSV3(lost, n);
        if (n.y >= probe.cosSlope)
        {
            back = (m3Vec3){0.0f, lost / n.y, 0.0f};
        }
        else if (n.y > 0.0f && level > 0.1f)
        {
            back = (m3Vec3){lost * n.x / (level * level), 0.0f, lost * n.z / (level * level)};
        }
        float room = RoomBack(world, probe, back, near.separation);
        pos.x += (double)(room * back.x);
        pos.y += (double)(room * back.y);
        pos.z += (double)(room * back.z);
        if (room * m3Length3(back) <= 0.01f * probe.skin)
        {
            // No room beside: the floor still gets its skin.
            if (probe.toward.y < 0.0f)
            {
                break;
            }
            probe.toward = (m3Vec3){0.0f, -1.0f, 0.0f};
        }
    }
    return pos;
}

// The push: a blocked move shoves a dynamic body with impulse = mass *
// blocked displacement into the surface. Per tick that displacement IS the
// walker's velocity in tick units, so the momentum flux comes out mass *
// speed with no dt anywhere. Walkable floors are standing, not pushing
// (weight is not modeled), and bodies heavier than pushMaxMassRatio * mass
// are walls by contract.
static void PushBody(m3World* world, int32_t slot, const m3CastResult* hit, m3Vec3 way, float len,
                     float advance)
{
    int32_t body = world->shapes.shapeBody[hit->shapeId.index1 - 1];
    m3Vec3 n = hit->normal;
    float mass = world->characters.charMass[slot];
    float blocked = len - advance;
    float into = -m3Dot3(way, n) * (1.0f / len);
    if (world->bodies.types[body] != (uint8_t)m3_dynamicBody ||
        n.y >= world->characters.charCosSlope[slot] || !(world->bodies.invMass[body] > 0.0f) ||
        !(world->characters.charPushMax[slot] > 0.0f) ||
        !(1.0f <= world->characters.charPushMax[slot] * mass * world->bodies.invMass[body]) ||
        !(blocked > 0.0f) || !(into > 0.0f))
    {
        return;
    }
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 rlc = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    m3Vec3 arm = {(float)(hit->point.x - xf->p.x) - rlc.x, (float)(hit->point.y - xf->p.y) - rlc.y,
                  (float)(hit->point.z - xf->p.z) - rlc.z};
    m3PushHeld(world, body, -mass * blocked * into, n, arm);
    world->bodies.awake[body] = 1;
    world->bodies.sleepTimes[body] = 0.0f;
}

// The step maneuver: lift, advance, land. The advance is tried far enough
// to come over the edge the walker was stopped a skin before, so a slow one
// climbs too; it goes only as far as its move. The capsule rises along the
// edge from move to move.
M3_NODISCARD static bool StepUp(m3World* world, int32_t slot, const m3CastResult* hit, m3Pos3* pos,
                                m3Vec3* remaining)
{
    float stepHeight = world->characters.charStepHeight[slot];
    float skin = world->characters.charSkin[slot];
    m3Vec3 level = {remaining->x, 0.0f, remaining->z};
    float len = m3Length3(level);
    if (!(stepHeight > 0.0f) || !(len > 1.0e-5f))
    {
        return false;
    }
    m3Vec3 forward = m3MulSV3(1.0f / len, level);
    float most = stepHeight + skin;
    m3CastResult up = CharacterCast(world, slot, *pos, (m3Vec3){0.0f, most, 0.0f});
    float lift = up.hit ? m3MaxF(up.fraction * most - CastSkin(world, slot), 0.0f) : most;
    m3Pos3 lifted = {pos->x, pos->y + (double)lift, pos->z};
    float across = sqrtf(hit->normal.x * hit->normal.x + hit->normal.z * hit->normal.z);
    float past = len + (1.5f * skin + 2.0f * s_castDepth) / m3MaxF(across, 0.25f);
    m3CastResult ahead;
    float free = FreeWay(world, slot, lifted, m3MulSV3(past, forward), past, &ahead);
    m3Pos3 over = {lifted.x + (double)(free * forward.x), lifted.y,
                   lifted.z + (double)(free * forward.z)};
    m3CastResult floor;
    if (!(free > skin) || !FloorTouched(world, slot, over, lift, &floor) ||
        !StepReaches(world, slot, *pos, &floor))
    {
        return false;
    }
    float go = m3MinF(free, len);
    m3Pos3 advanced = {lifted.x + (double)(go * forward.x), lifted.y,
                       lifted.z + (double)(go * forward.z)};
    float reach = lift + CastSkin(world, slot);
    m3CastResult land = CharacterCast(world, slot, advanced, (m3Vec3){0.0f, -reach, 0.0f});
    float drop =
        land.hit ? m3ClampF(land.fraction * reach - CastSkin(world, slot), 0.0f, lift) : lift;
    *pos = (m3Pos3){advanced.x, advanced.y - (double)drop, advanced.z};
    RecordGround(world, slot, &floor);
    // The horizontal budget is spent; vertical intent (host gravity)
    // dissolves into the landing.
    *remaining = m3MulSV3(1.0f - go / len, level);
    return true;
}

// What is left of a move after a hit on n: everything not traveled, minus
// its part into the surface. Ground it can stand on carries the downward
// part, so nothing slides down such ground or back off a step's edge. A way
// that leads back into the surface hit before goes along the crease between
// the two, or a gutter of steep faces would hold a walker.
static m3Vec3 SlideAlong(m3Vec3 left, m3Vec3 n, m3Vec3 before, float cosSlope)
{
    if (n.y >= cosSlope && left.y < 0.0f)
    {
        left.y = 0.0f;
    }
    m3Vec3 slide = m3Sub3(left, m3MulSV3(m3MinF(m3Dot3(left, n), 0.0f), n));
    if (m3Dot3(slide, before) < 0.0f)
    {
        m3Vec3 crease = m3Cross3(before, n);
        float size2 = m3Dot3(crease, crease);
        slide = size2 > 1.0e-6f ? m3MulSV3(m3Dot3(left, crease) / size2, crease)
                                : (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    return slide;
}

// The normal to slide along after a hit. A way that only brushes past an
// edge meets it with a normal square to the way, and a slide along that
// would leave the way as it is and the character where it is. There it goes
// around the nearest surface the way leads to.
static m3Vec3 SlideNormal(const m3World* world, int32_t slot, m3Pos3 pos, m3Vec3 way, float len,
                          m3Vec3 n)
{
    if (m3Dot3(way, n) < -0.05f * len)
    {
        return n;
    }
    m3MoverProbe probe = {.center = pos,
                          .halfHeight = world->characters.charHalfHeight[slot],
                          .radius = world->characters.charRadius[slot],
                          .skin = world->characters.charSkin[slot] + len,
                          .cosSlope = world->characters.charCosSlope[slot],
                          .dynamicWalls = true,
                          .ignoreBody = world->characters.charBody[slot],
                          .toward = way};
    m3MoverPlane near;
    return m3TightestMoverPlane(world, &probe, &near) ? near.normal : n;
}

void m3CharacterMoveInternal(m3World* world, int32_t slot, m3Vec3 translation)
{
    int32_t body = world->characters.charBody[slot];
    m3Pos3 pos = world->bodies.transforms[body].p;
    m3Vec3 remaining = translation;
    float cosSlope = world->characters.charCosSlope[slot];
    int wasDescending = translation.y < 0.0f;
    int wasGrounded = world->characters.charGrounded[slot] != 0;
    bool stepped = false;
    bool moved = false;
    m3Vec3 before = {0.0f, 0.0f, 0.0f}; // the surface hit last
    ClearGround(world, slot);

    for (int32_t iteration = 0; iteration < M3_CHARACTER_SLIDE_ITERATIONS; ++iteration)
    {
        float len2 = m3Dot3(remaining, remaining);
        if (len2 < 1.0e-10f)
        {
            break;
        }
        moved = true;
        float len = sqrtf(len2);
        m3CastResult hit;
        float advance = FreeWay(world, slot, pos, remaining, len, &hit);
        if (!hit.hit)
        {
            pos.x += (double)remaining.x;
            pos.y += (double)remaining.y;
            pos.z += (double)remaining.z;
            break;
        }
        // A grounded walker blocked by a steep face tries to step up it;
        // otherwise the face is a wall and the slide below owns it.
        if (wasGrounded && hit.normal.y < cosSlope && StepUp(world, slot, &hit, &pos, &remaining))
        {
            stepped = true;
            continue;
        }
        // Advance to the hit, keeping the skin (never park flush: the
        // next cast would start overlapped and report zero forever).
        // The skin retreat is NOT lost: it returns to the slide
        // budget, or a hundred grounded ticks would each quietly eat
        // a skin of distance.
        float inv = 1.0f / len;
        pos.x += (double)(remaining.x * inv * advance);
        pos.y += (double)(remaining.y * inv * advance);
        pos.z += (double)(remaining.z * inv * advance);
        m3Vec3 n = hit.normal;
        if (n.y >= cosSlope)
        {
            RecordGround(world, slot, &hit);
        }
        PushBody(world, slot, &hit, remaining, len, advance);
        // A steep face is a WALL: the slide may never mint upward motion
        // out of horizontal intent, or walkers would creep up cliffs one
        // skin at a time.
        n = SlideNormal(world, slot, pos, remaining, len, n);
        remaining = SlideAlong(m3MulSV3(1.0f - advance * inv, remaining), n, before, cosSlope);
        before = n;
        if (n.y < cosSlope && remaining.y > 0.0f && translation.y <= 0.0f)
        {
            remaining.y = 0.0f;
        }
    }

    // Snap to ground: a descending character glues to walkable
    // floor within snapDistance (stairs and edges stay under foot);
    // no floor in reach means airborne.
    if (wasDescending || world->characters.charGrounded[slot] != 0)
    {
        m3CastResult down = CharacterCast(world, slot, pos,
                                          (m3Vec3){0.0f, -world->characters.charSnap[slot], 0.0f});
        m3CastResult floorHit;
        memset(&floorHit, 0, sizeof(floorHit));
        if (down.hit &&
            (down.normal.y >= cosSlope ||
             WalkableBelow(world, slot, pos, world->characters.charSnap[slot], &floorHit)))
        {
            float drop = down.fraction * world->characters.charSnap[slot] - CastSkin(world, slot);
            if (drop > 0.0f)
            {
                pos.y -= (double)drop;
            }
            if (down.normal.y >= cosSlope)
            {
                RecordGround(world, slot, &down);
            }
            else
            {
                RecordGround(world, slot, &floorHit);
            }
        }
        else if (!down.hit)
        {
            ClearGround(world, slot);
        }
    }

    if (moved)
    {
        pos = KeepSkin(world, slot, pos, stepped);
    }
    // Write the kinematic body's new pose (rotation stays identity:
    // characters translate; facing is the host's render concern).
    world->bodies.transforms[body].p = m3HoldPosition(pos);
    m3RefreshBodyProxies(world, body);
    world->bodies.sleepTimes[body] = 0.0f;
}

static void RefreshGroundingCore(m3World* world, int32_t slot)
{
    m3Pos3 pos = world->bodies.transforms[world->characters.charBody[slot]].p;
    m3CastResult down =
        CharacterCast(world, slot, pos, (m3Vec3){0.0f, -world->characters.charSnap[slot], 0.0f});
    m3CastResult floorHit;
    memset(&floorHit, 0, sizeof(floorHit));
    if (down.hit && down.normal.y >= world->characters.charCosSlope[slot])
    {
        RecordGround(world, slot, &down); // the floor may be a NEW body
    }
    else if (down.hit &&
             WalkableBelow(world, slot, pos, world->characters.charSnap[slot], &floorHit))
    {
        RecordGround(world, slot, &floorHit);
    }
    else
    {
        // The floor is gone: airborne the same step it vanished.
        ClearGround(world, slot);
    }
}

void m3CharacterRefreshGrounding(m3World* world, int32_t slot)
{
    if (world->characters.charGrounded[slot] == 0)
    {
        return; // airborne already tells the truth
    }
    RefreshGroundingCore(world, slot);
}

// Riders: after the step integrates every body, grounded
// characters follow their ground body's rigid motion through the
// regular slide casts, so platforms ferry walkers and walls still
// block them. Serial in slot order: canonical. The begin-of-step
// origin is reconstructed from the continuous pass's COM and
// rotation capture; identical inputs give bit-identical rotation
// math, so an unmoved body compares equal and carries nobody.
void m3CharacterCarryRiders(m3World* world, const m3Pos3* com0, const m3Quat* rot0)
{
    for (int32_t slot = 0; slot < world->characters.charPool.maxIndex; ++slot)
    {
        if (world->characters.charPool.alive[slot] == 0 ||
            world->characters.charGrounded[slot] == 0)
        {
            continue;
        }
        int32_t under = world->characters.charGroundBody[slot];
        if (under < 0 || world->bodies.bodyPool.alive[under] == 0 ||
            world->bodies.bodyPool.generations[under] != world->characters.charGroundGen[slot])
        {
            continue; // the floor body is gone; Move retells the truth
        }
        m3Vec3 rlc0 = m3RotateVec3(rot0[under], world->bodies.localCenters[under]);
        m3Pos3 old = {com0[under].x - (double)rlc0.x, com0[under].y - (double)rlc0.y,
                      com0[under].z - (double)rlc0.z};
        const m3Transform* now = &world->bodies.transforms[under];
        // Bitwise identity is the question here, so memcmp is right.
        // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison)
        if (memcmp(&rot0[under], &now->q, sizeof(m3Quat)) == 0 && old.x == now->p.x &&
            old.y == now->p.y && old.z == now->p.z)
        {
            continue; // the floor did not move this step
        }
        m3Pos3 p0 = world->bodies.transforms[world->characters.charBody[slot]].p;
        m3Vec3 rel = {(float)(p0.x - old.x), (float)(p0.y - old.y), (float)(p0.z - old.z)};
        m3Vec3 out = m3RotateVec3(now->q, m3InvRotateVec3(rot0[under], rel));
        m3Vec3 carry = {(float)(now->p.x + (double)out.x - p0.x),
                        (float)(now->p.y + (double)out.y - p0.y),
                        (float)(now->p.z + (double)out.z - p0.z)};
        m3CharacterMoveInternal(world, slot, carry);
        // A pure sideways carry ends the slide with no floor
        // contact and Move's snap only serves descents; the rider
        // still deserves the grounding truth, so ask the floor
        // classifier directly (it re-grounds within snapDistance
        // or reports that the ride ended in air).
        RefreshGroundingCore(world, slot);
    }
}

static M3_NOINLINE m3Result CreateCharacterWorker(m3World* world, const m3CharacterDef* def,
                                                  m3CharacterId* characterOut)
{
    if (characterOut == NULL)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    *characterOut = m3_nullCharacterId;
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    if (world == NULL || def == NULL || def->internalValue != M3_CHARACTER_COOKIE)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    int32_t slot = m3CreateCharacterInternal(world, def);
    if (slot < 0)
    {
        return m3CreateRefusal(world, slot);
    }
    m3CharacterId id = {slot + 1, world->characters.charPool.generations[slot]};
    if (world->recorder.journalActive != 0)
    {
        m3OpCreateCharacter record;
        memset(&record, 0, sizeof(record));
        m3JournalCharacterDef(&record.def, def);
        record.expected = id;
        m3JournalRecord(world, m3_opCreateCharacter, &record, (int32_t)sizeof(record));
    }
    *characterOut = id;
    return m3_success;
}

m3Result m3CreateCharacter(m3World* world, const m3CharacterDef* def, m3CharacterId* characterOut)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = CreateCharacterWorker(world, def, characterOut);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE m3Result DestroyCharacterWorker(m3World* world, m3CharacterId character)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        return m3Refuse(world, m3MissingId(world, character.index1));
    }
    if (world->recorder.journalActive != 0)
    {
        m3JournalRecord(world, m3_opDestroyCharacter, &character, (int32_t)sizeof(character));
    }
    m3DestroyCharacterInternal(world, slot);
    return m3_success;
}

m3Result m3DestroyCharacter(m3World* world, m3CharacterId character)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = DestroyCharacterWorker(world, character);
    m3FloatEnvLeave(env);
    return result;
}

bool m3Character_IsValid(const m3World* world, m3CharacterId character)
{
    return m3CharacterSlot(world, character) >= 0;
}

static M3_NOINLINE void CharacterMoveWorker(m3World* world, m3CharacterId character,
                                            m3Vec3 translation)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0 || !m3CharacterMoveValid(translation))
    {
        // A stale id or a hostile move (non-finite, or past the caster's
        // float budget) changes nothing, never journals and counts once.
        m3Refuse(world, slot < 0 ? m3MissingId(world, character.index1) : m3_errorInvalid);
        return;
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpCharacterMove record;
        memset(&record, 0, sizeof(record));
        record.id = character;
        record.translation = translation;
        m3JournalRecord(world, m3_opCharacterMove, &record, (int32_t)sizeof(record));
    }
    m3CharacterMoveInternal(world, slot, translation);
}

void m3Character_Move(m3World* world, m3CharacterId character, m3Vec3 translation)
{
    uint64_t env = m3FloatEnvEnter();
    CharacterMoveWorker(world, character, translation);
    m3FloatEnvLeave(env);
}

static M3_NOINLINE m3Pos3 CharacterGetPositionWorker(const m3World* world, m3CharacterId character)
{
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        m3Refuse(world, m3_errorInvalid);
        return (m3Pos3){0.0, 0.0, 0.0};
    }
    return world->bodies.transforms[world->characters.charBody[slot]].p;
}

m3Pos3 m3Character_GetPosition(const m3World* world, m3CharacterId character)
{
    uint64_t env = m3FloatEnvEnter();
    m3Pos3 result = CharacterGetPositionWorker(world, character);
    m3FloatEnvLeave(env);
    return result;
}

bool m3Character_IsGrounded(const m3World* world, m3CharacterId character)
{
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        m3Refuse(world, m3MissingId(world, character.index1));
        return false;
    }
    return world->characters.charGrounded[slot] != 0;
}

static M3_NOINLINE m3Vec3 CharacterGetGroundNormalWorker(const m3World* world,
                                                         m3CharacterId character)
{
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        m3Refuse(world, m3_errorInvalid);
        return (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    return world->characters.charGroundNormal[slot];
}

m3Vec3 m3Character_GetGroundNormal(const m3World* world, m3CharacterId character)
{
    uint64_t env = m3FloatEnvEnter();
    m3Vec3 result = CharacterGetGroundNormalWorker(world, character);
    m3FloatEnvLeave(env);
    return result;
}

m3BodyId m3Character_GetGroundBody(const m3World* world, m3CharacterId character)
{
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        m3Refuse(world, m3MissingId(world, character.index1));
        return m3_nullBodyId;
    }
    if (world->characters.charGrounded[slot] == 0)
    {
        return m3_nullBodyId;
    }
    int32_t under = world->characters.charGroundBody[slot];
    if (under < 0 || world->bodies.bodyPool.alive[under] == 0 ||
        world->bodies.bodyPool.generations[under] != world->characters.charGroundGen[slot])
    {
        return m3_nullBodyId; // destroyed or recycled: no impostors
    }
    return (m3BodyId){under + 1, world->bodies.bodyPool.generations[under]};
}

// The stance change: resize the capsule FEET ANCHORED. The
// veto casts the GROWN capsule at its new pose through the exact
// core every move uses (m3CastConvexClosestEx reports an initial
// overlap as a fraction-zero hit, so a wall against a wider radius
// refuses just like a pressing ceiling); the cast reaches one skin
// upward so the standing gap survives the change. Shrinks skip the
// veto by law: removing volume cannot create contact.
m3Result m3CharacterStanceInternal(m3World* world, int32_t slot, float halfHeight, float radius)
{
    m3Result size = m3BothChecks(m3CheckRange(halfHeight, M3_MIN_STANCE, M3_STANCE_LIMIT),
                                 m3CheckRange(radius, M3_MIN_STANCE, M3_STANCE_LIMIT));
    if (size != m3_success)
    {
        // Hostile dimensions never touch state. The public call counts
        // them as misuse; a replayed tape is data and counts nothing.
        return size;
    }
    int32_t body = world->characters.charBody[slot];
    int32_t shape = world->bodies.bodyShapeHead[body]; // the capsule is the
                                                       // character's only shape
    if (shape < 0 || world->shapes.shapeType[shape] != (uint8_t)m3_capsuleShape)
    {
        // Unreachable: no call may destroy or reshape a character's own
        // capsule. Were one to, the stance must still write nothing.
        M3_ASSERT(false);
        return m3_errorState;
    }
    float oldHh = world->characters.charHalfHeight[slot];
    float oldR = world->characters.charRadius[slot];
    float rise = (halfHeight + radius) - (oldHh + oldR); // feet anchor
    m3Pos3 newCenter = world->bodies.transforms[body].p;
    newCenter.y += (double)rise;
    int grows = halfHeight > oldHh || radius > oldR;
    if (grows)
    {
        m3Vec3 points[2] = {{0.0f, halfHeight, 0.0f}, {0.0f, -halfHeight, 0.0f}};
        m3CastResult hit =
            m3CastConvexClosestEx(world, newCenter, points, 2, radius,
                                  (m3Vec3){0.0f, world->characters.charSkin[slot], 0.0f}, body);
        if (hit.hit)
        {
            return m3_errorState; // the stand-up veto: something presses
        }
    }
    world->characters.charHalfHeight[slot] = halfHeight;
    world->characters.charRadius[slot] = radius;
    world->shapes.shapeGeom[shape].v = (m3Vec3){0.0f, halfHeight, 0.0f};
    world->shapes.shapeGeom[shape].v2 = (m3Vec3){0.0f, -halfHeight, 0.0f};
    world->shapes.shapeGeom[shape].s = radius;
    m3RestartStillness(world, body); // the capsule changed under the body
    world->bodies.transforms[body].p = m3HoldPosition(newCenter);
    m3RefreshBodyProxies(world, body);
    world->bodies.sleepTimes[body] = 0.0f;
    // The grounded state stays correct through the resize (the same
    // refresh a restore runs).
    RefreshGroundingCore(world, slot);
    return m3_success;
}

static M3_NOINLINE m3Result CharacterSetStanceWorker(m3World* world, m3CharacterId character,
                                                     float halfHeight, float radius)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        return m3Refuse(world, m3MissingId(world, character.index1));
    }
    m3Result result = m3CharacterStanceInternal(world, slot, halfHeight, radius);
    if (result == m3_errorInvalid || result == m3_errorLimit)
    {
        return m3Refuse(world, result); // hostile dimensions
    }
    if (result != m3_success)
    {
        return result; // vetoed: not misuse, and never journals
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpCharacterStance record;
        memset(&record, 0, sizeof(record));
        record.id = character;
        record.halfHeight = halfHeight;
        record.radius = radius;
        m3JournalRecord(world, m3_opCharacterStance, &record, (int32_t)sizeof(record));
    }
    return m3_success;
}

m3Result m3Character_SetStance(m3World* world, m3CharacterId character, float halfHeight,
                               float radius)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = CharacterSetStanceWorker(world, character, halfHeight, radius);
    m3FloatEnvLeave(env);
    return result;
}

void m3Character_GetStance(const m3World* world, m3CharacterId character, float* halfHeightOut,
                           float* radiusOut)
{
    int32_t slot = m3CharacterSlot(world, character);
    if (slot < 0)
    {
        m3Refuse(world, m3MissingId(world, character.index1));
    }
    if (halfHeightOut != NULL)
    {
        *halfHeightOut = slot >= 0 ? world->characters.charHalfHeight[slot] : 0.0f;
    }
    if (radiusOut != NULL)
    {
        *radiusOut = slot >= 0 ? world->characters.charRadius[slot] : 0.0f;
    }
}
