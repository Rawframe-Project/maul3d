// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The character controller core: collide-and-slide over the
// engine's own convex casts, deterministic front to back. The
// character owns a zero-velocity kinematic capsule body: the solver
// never moves it, dynamics collide with it, and every displacement
// is a journaled command that replays and rolls back like any other
// mutation.

#include "maul3d/character.h"

#include "body.h"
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
        m3DestroyBodyInternal(world, body);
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
        m3DestroyBodyInternal(world, body);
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

// The floor classifier: a ray straight down the capsule
// axis. Capsule casts landing on a stair edge report the CORNER
// normal, which reads as unwalkable; the surface under the axis is
// the truth a walker cares about. The ray starts inside our own
// capsule, and the ray contract (start-inside misses) filters self
// for free.
M3_NODISCARD static bool WalkableBelow(m3World* world, int32_t slot, m3Pos3 center, float reach,
                                       m3CastResult* outHit)
{
    float depth = world->characters.charHalfHeight[slot] + world->characters.charRadius[slot] +
                  reach + world->characters.charSkin[slot];
    m3CastResult hit = m3RayClosestInternal(world, center, (m3Vec3){0.0f, -depth, 0.0f});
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
    float skin = world->characters.charSkin[slot];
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

// Gives back the skin a move took: a move that ends just short of a surface
// meets nothing, and without its skin a later one would begin on the
// surface, where every cast ends at once. Off a floor the way back is up
// and off a wall sideways, so that no wall is climbed. A character on a
// step's edge stands above it, and is not sent back off it. One that
// something came into, deeper than a move ends, stays where it is.
static m3Pos3 KeepSkin(const m3World* world, int32_t slot, m3Pos3 pos, bool stepped)
{
    m3MoverProbe probe = {.halfHeight = world->characters.charHalfHeight[slot],
                          .radius = world->characters.charRadius[slot],
                          .skin = world->characters.charSkin[slot],
                          .cosSlope = world->characters.charCosSlope[slot],
                          .ignoreBody = world->characters.charBody[slot]};
    const float linearSlop = 0.005f;
    for (int32_t round = 0; round < M3_CHARACTER_SLIDE_ITERATIONS; ++round)
    {
        probe.center = pos;
        m3MoverPlane near;
        if (!m3TightestMoverPlane(world, &probe, &near))
        {
            break;
        }
        float lost = probe.skin - near.separation;
        if (lost <= 0.01f * probe.skin || near.separation < -linearSlop ||
            (stepped && near.normal.y > 0.0f && near.normal.y < probe.cosSlope))
        {
            break;
        }
        m3Vec3 n = near.normal;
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

void m3CharacterMoveInternal(m3World* world, int32_t slot, m3Vec3 translation)
{
    int32_t body = world->characters.charBody[slot];
    m3Pos3 pos = world->bodies.transforms[body].p;
    m3Vec3 remaining = translation;
    float skin = world->characters.charSkin[slot];
    float cosSlope = world->characters.charCosSlope[slot];
    float stepHeight = world->characters.charStepHeight[slot];
    int wasDescending = translation.y < 0.0f;
    int wasGrounded = world->characters.charGrounded[slot] != 0;
    bool stepped = false;
    bool moved = false;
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
        // The stair maneuver: a grounded walker blocked by a
        // steep face tries the classic lift, advance, land triple.
        // Accept only a walkable landing that clears no more than
        // one step height; otherwise the face is a wall and the
        // slide below owns it.
        if (wasGrounded && stepHeight > 0.0f && hit.normal.y < cosSlope &&
            remaining.x * remaining.x + remaining.z * remaining.z > 1.0e-10f)
        {
            m3CastResult up = CharacterCast(world, slot, pos, (m3Vec3){0.0f, stepHeight, 0.0f});
            float lift = up.hit ? m3MaxF(up.fraction * stepHeight - skin, 0.0f) : stepHeight;
            m3Pos3 lifted = {pos.x, pos.y + (double)lift, pos.z};
            m3Vec3 horizontal = {remaining.x, 0.0f, remaining.z};
            float hLen2 = m3Dot3(horizontal, horizontal);
            float hLen = sqrtf(hLen2);
            m3CastResult fwd;
            float go = FreeWay(world, slot, lifted, horizontal, hLen, &fwd);
            if (go > skin)
            {
                float invH = hLen > 0.0f ? 1.0f / hLen : 0.0f;
                m3Pos3 advanced = {lifted.x + (double)(horizontal.x * invH * go), lifted.y,
                                   lifted.z + (double)(horizontal.z * invH * go)};
                float reach = lift + stepHeight;
                m3CastResult land =
                    CharacterCast(world, slot, advanced, (m3Vec3){0.0f, -reach, 0.0f});
                m3CastResult floorHit = {0};
                // Acceptance is the RAY'S alone, and the ray probes
                // HALF A RADIUS AHEAD of the landing axis. A steep
                // ramp rising out of a walkable floor blocks the
                // capsule surface while the axis still hangs over
                // the flat ground behind the crease; an axis ray
                // would bless that landing forever, one step height
                // per tick (the sixty-degree ramp taught this). The
                // forward probe lets the steep face shadow the low
                // floor, so the ramp refuses while stair landings,
                // whose treads carry the probe, keep answering yes.
                // The probe start stays strictly inside our capsule,
                // so the ray's start-inside contract still filters
                // self. And the net rise must fit one step height.
                float probeAhead = 0.5f * world->characters.charRadius[slot];
                m3Pos3 probe = {advanced.x + (double)(horizontal.x * invH * probeAhead), advanced.y,
                                advanced.z + (double)(horizontal.z * invH * probeAhead)};
                float drop = land.hit ? m3MaxF(land.fraction * reach - skin, 0.0f) : 0.0f;
                double landedY = advanced.y - (double)drop;
                if (land.hit && WalkableBelow(world, slot, probe, reach, &floorHit) &&
                    landedY - pos.y <= (double)(stepHeight + skin))
                {
                    pos = (m3Pos3){advanced.x, landedY, advanced.z};
                    RecordGround(world, slot, &floorHit);
                    // The horizontal budget is spent; vertical intent
                    // (host gravity) dissolves into the landing.
                    float spent = hLen > 0.0f ? go * invH : 1.0f;
                    remaining = m3MulSV3(1.0f - spent, horizontal);
                    stepped = true;
                    continue;
                }
            }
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
        // The push: a blocked move shoves a dynamic body with
        // impulse = mass * blocked displacement into the surface.
        // Per tick that displacement IS the walker's velocity in
        // tick units, so the momentum flux comes out mass * speed
        // with no dt anywhere. Walkable floors are standing, not
        // pushing (weight is not modeled), and bodies heavier than
        // pushMaxMassRatio * mass are walls by contract.
        {
            int32_t hitShape = hit.shapeId.index1 - 1;
            int32_t hitBody = world->shapes.shapeBody[hitShape];
            float blocked = len - advance;
            float into = -m3Dot3(remaining, n) * inv;
            if (world->bodies.types[hitBody] == (uint8_t)m3_dynamicBody && n.y < cosSlope &&
                world->bodies.invMass[hitBody] > 0.0f &&
                world->characters.charPushMax[slot] > 0.0f &&
                1.0f <= world->characters.charPushMax[slot] * world->characters.charMass[slot] *
                            world->bodies.invMass[hitBody] &&
                blocked > 0.0f && into > 0.0f)
            {
                m3Vec3 rlc = m3RotateVec3(world->bodies.transforms[hitBody].q,
                                          world->bodies.localCenters[hitBody]);
                m3Vec3 arm = {(float)(hit.point.x - world->bodies.transforms[hitBody].p.x) - rlc.x,
                              (float)(hit.point.y - world->bodies.transforms[hitBody].p.y) - rlc.y,
                              (float)(hit.point.z - world->bodies.transforms[hitBody].p.z) - rlc.z};
                float mass = world->characters.charMass[slot];
                m3PushHeld(world, hitBody, -mass * blocked * into, n, arm);
                world->bodies.awake[hitBody] = 1;
                world->bodies.sleepTimes[hitBody] = 0.0f;
            }
        }
        // Slide: everything not actually traveled stays in the
        // budget, minus its component into the surface. A steep
        // face is a WALL: the slide may never mint upward motion
        // out of horizontal intent, or walkers would creep up
        // cliffs one skin at a time.
        m3Vec3 leftover = m3MulSV3(1.0f - advance * inv, remaining);
        remaining = m3Sub3(leftover, m3MulSV3(m3Dot3(leftover, n), n));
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
            float drop = down.fraction * world->characters.charSnap[slot] - skin;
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
