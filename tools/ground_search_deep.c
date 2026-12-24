// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The group of ground_search that asks whether a step holds what it could
// hold. Its bodies are so slow that all they can meet in a step lies within a
// contact's reach as it begins, so none may be deeper in the ground at the
// end than at the start. How deep one is, is computed here, from the ground's
// own triangles and columns.

#include "ground_search_ground.h"

#include <float.h>
#include <math.h>
#include <stdio.h>

enum
{
    BODIES = 40,
    STEPS = 6,
    ALONG = 17 // places along a capsule's axis
};

// How deep a ball or a capsule is in the ground, less than none above it.
static double DepthOf(const RoughGround* deep, m3World* world, m3BodyId body, double radius,
                      double length)
{
    m3Pos3 at = m3Body_GetPosition(world, body);
    m3Vec3 axis = m3Body_GetWorldVector(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    double deepest = -DBL_MAX;
    int32_t places = length > 0.0 ? ALONG : 1;
    for (int32_t k = 0; k < places; ++k)
    {
        double t = places > 1 ? length * (2.0 * k / (ALONG - 1) - 1.0) : 0.0;
        GroundPoint p = {at.x + t * (double)axis.x, at.y + t * (double)axis.y,
                         at.z + t * (double)axis.z};
        double over = SearchOver(deep, p);
        deepest = fmax(deepest, radius - over);
    }
    return deepest;
}

typedef struct Slow
{
    m3BodyId body;
    double radius;
    double length; // half the axis, 0 for a ball
    double deep;   // as the step begins
    double worst;  // how much deeper one step brought it
    double start;  // how deep it was before that step
    int32_t step;
    m3Vec3 v; // and how fast
} Slow;

// Sets a body over the ground, up to 18 mm above it and mostly on its way down.
static void AddSlow(m3World* world, SearchRandom* random, const RoughGround* deep, double speed,
                    Slow* s)
{
    double span = deep->cell * GROUND_CELLS;
    s->radius = fmin(deep->cell * pow(10.0, SearchBetween(random, -0.4, 1.0)), 0.3 * span);
    s->length = SearchChance(random, 0.5) ? 0.0 : 0.7 * s->radius;
    double turn = SearchBetween(random, -1.5, 1.5);
    double lean = SearchBetween(random, -0.7, 0.7);
    m3Quat yaw = {0.0f, (float)sin(turn), 0.0f, (float)cos(turn)};
    m3Quat pitch = {0.0f, 0.0f, (float)sin(0.5 * lean), (float)cos(0.5 * lean)};
    m3Pos3 at = {span * SearchBetween(random, 0.4, 0.6), 0.0,
                 span * SearchBetween(random, 0.4, 0.6)};
    s->body = SearchBody(world, m3_dynamicBody, at, m3MulQuat(yaw, pitch));
    m3ShapeDef def = SearchLoose();
    def.density = 1000.0f;
    def.friction = SearchChance(random, 0.5) ? 0.0f : 0.6f;
    m3ShapeId id;
    if (s->length > 0.0)
    {
        m3Capsule capsule = {
            {-(float)s->length, 0.0f, 0.0f}, {(float)s->length, 0.0f, 0.0f}, (float)s->radius};
        SearchCheck(m3CreateCapsuleShape(world, s->body, &def, &capsule, &id));
    }
    else
    {
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, (float)s->radius};
        SearchCheck(m3CreateSphereShape(world, s->body, &def, &ball, &id));
    }
    // From above, down to where the gap is the one that is asked for.
    double gap = SearchBetween(random, 0.0, 0.018);
    at.y = 7.0 * deep->cell + deep->bump + 3.0 * s->radius;
    for (int32_t k = 0; k < 60; ++k)
    {
        m3Body_SetTransform(world, s->body, at, m3Body_GetRotation(world, s->body));
        double apart = -DepthOf(deep, world, s->body, s->radius, s->length);
        if (apart - gap < 1.0e-5)
        {
            break;
        }
        at.y -= apart - gap; // never past the ground: the way down is no shorter
    }
    m3Vec3 v = {(float)(speed * SearchBetween(random, -0.6, 0.6)),
                (float)(speed * SearchBetween(random, -0.8, 0.1)),
                (float)(speed * SearchBetween(random, -0.6, 0.6))};
    m3Body_SetLinearVelocity(world, s->body, v);
    s->deep = DepthOf(deep, world, s->body, s->radius, s->length);
    s->worst = 0.0;
    s->start = 0.0;
    s->step = 0;
    s->v = v;
}

// How far a step can bring any part of a body, with what gravity adds.
static double WayOf(m3World* world, const Slow* s)
{
    m3Vec3 v = m3Body_GetLinearVelocity(world, s->body);
    m3Vec3 w = m3Body_GetAngularVelocity(world, s->body);
    double speed = sqrt((double)(v.x * v.x + v.y * v.y + v.z * v.z)) + 10.0 / 60.0;
    double spin = s->length * sqrt((double)(w.x * w.x + w.y * w.y + w.z * w.z));
    return (speed + spin) / 60.0;
}

void SearchDeep(SearchTally* tally, uint64_t seed, int32_t scene)
{
    static RoughGround deep;
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 6100000u);
    SearchPickGround(&random, scene, &deep);
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 1;
    def.shapeCapacity = BODIES + 1;
    def.voxelCapacity = 1;
    m3World* world = SearchWorld(&def);
    SearchMakeGround(world, &random, &deep);
    double speed = SearchBetween(&random, 0.1, 0.95);
    Slow slow[BODIES];
    for (int32_t i = 0; i < BODIES; ++i)
    {
        AddSlow(world, &random, &deep, speed, &slow[i]);
    }
    for (int32_t step = 0; step < STEPS; ++step)
    {
        m3Vec3 before[BODIES];
        bool within[BODIES]; // the whole way is within a contact's 2 cm
        for (int32_t i = 0; i < BODIES; ++i)
        {
            within[i] = WayOf(world, &slow[i]) < 0.02;
            before[i] = m3Body_GetLinearVelocity(world, slow[i].body);
        }
        SearchSteps(world, 1);
        for (int32_t i = 0; i < BODIES; ++i)
        {
            Slow* s = &slow[i];
            double now = DepthOf(&deep, world, s->body, s->radius, s->length);
            double deeper = now - fmax(s->deep, 0.0);
            if (within[i] && deeper > s->worst)
            {
                s->worst = deeper;
                s->start = s->deep;
                s->step = step;
                s->v = before[i];
            }
            s->deep = now;
        }
    }
    for (int32_t i = 0; i < BODIES; ++i)
    {
        const Slow* s = &slow[i];
        SearchCount(
            tally, s->worst / 0.002, s->worst > 0.01,
            "scene %d body %d: %.1f mm deeper after step %d, %.1f mm deep before; %c, cells "
            "of %.2f, bumps of %.3f, radius %.3f axis %.3f, at %.2f %.2f %.2f m/s",
            scene, i, 1e3 * s->worst, s->step, 1e3 * s->start, "mfv"[deep.kind], deep.cell,
            deep.bump, s->radius, 2.0 * s->length, (double)s->v.x, (double)s->v.y, (double)s->v.z);
    }
    m3DestroyWorld(world);
}
