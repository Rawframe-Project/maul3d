// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How the laws of tools/laws.c and tools/laws_scenes.c build their scenes and judge.

#include "laws.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// A miss as the line that the file would have, a little above what it is.
static void PrintLine(const Law* law, double share, const char* where)
{
    if (share >= LAW_BROKEN)
    {
        printf("%s broken %s\n", law->name, where);
        return;
    }
    printf("%s %.3g %s\n", law->name, 1.01 * share, where);
}

// Holds a miss against the file: one that is not there or is worse, but also one that has become
// better by more than half, or is no longer broken. Its line would let it go back unseen.
static void Miss(Law* law, double share, const char* where)
{
    law->misses += 1;
    const char* what = "a new miss";
    for (int32_t i = 0; i < law->knownCount; ++i)
    {
        LawMiss* known = &law->known[i];
        if (strcmp(known->where, where) == 0)
        {
            if (!known->met && share <= known->share && share >= 0.5 * known->share)
            {
                known->met = true;
                return;
            }
            what = known->met              ? "two cases of one name"
                   : share <= known->share ? "BETTER, its line is now"
                                           : "WORSE, now";
            known->met = true;
        }
    }
    law->wrong += 1;
    printf("  %s: ", what);
    PrintLine(law, share, where);
}

void LawAsk(Law* law, double error, double tolerance, const char* format, ...)
{
    char where[sizeof(law->where)];
    va_list args;
    va_start(args, format);
    (void)vsnprintf(where, sizeof(where), format, args);
    va_end(args);
    if (!(tolerance > 0.0 && isfinite(tolerance)))
    {
        printf("laws: %s, %s: no tolerance\n", law->name, where);
        exit(2);
    }
    double share = isfinite(error) ? fabs(error) / tolerance : LAW_BROKEN;
    if (share > 1.0)
    {
        Miss(law, share, where);
    }
    law->cases += 1;
    if (law->cases == 1 || share > law->worst)
    {
        memcpy(law->where, where, sizeof(where));
        law->worst = share;
        law->error = error;
        law->tolerance = tolerance;
    }
}

double LawIf(bool happened, double error)
{
    return happened ? error : (double)NAN;
}

const LawSetting k_lawSettings[LAW_SETTINGS] = {
    {60.0, 4, 0.0}, {30.0, 4, 0.0}, {240.0, 4, 0.0},
    {60.0, 1, 0.0}, {60.0, 8, 0.0}, {60.0, 4, 1.0e6},
};
const float k_lawSizes[LAW_SIZES] = {0.02f, 0.1f, 1.0f, 10.0f, 50.0f};

// What cannot be built cannot be asked: a scene that is refused is a fault of this tool.
void LawMust(m3Result result, const char* what)
{
    if (result != m3_success)
    {
        printf("laws: %s was refused: %s\n", what, m3GetResultName(result));
        exit(2);
    }
}

m3World* LawNewWorld(const m3WorldDef* def)
{
    m3World* world = NULL;
    LawMust(m3CreateWorld(def, &world), "a world");
    return world;
}

m3World* LawWorld(double gravity)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, -(float)gravity, 0.0f};
    def.enableSleep = false;
    return LawNewWorld(&def);
}

// Every body is somewhere: a place that is not a number passes most comparisons unseen.
static void AllFinite(const m3World* world)
{
    m3BodyId ids[128];
    int32_t count = m3World_GetBodies(world, ids, 128);
    if (count > 128)
    {
        printf("laws: a scene of more bodies than are looked at\n");
        exit(2);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        m3Pos3 p = m3Body_GetPosition(world, ids[i]);
        double v = LawLength(m3Body_GetLinearVelocity(world, ids[i]));
        double w = LawLength(m3Body_GetAngularVelocity(world, ids[i]));
        if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z) || !isfinite(v) || !isfinite(w))
        {
            printf("laws: a body is at no number\n");
            exit(2);
        }
    }
}

void LawHasRoom(const m3World* world)
{
    bool room = m3World_GetCounters(world).touchingDropped == 0;
    LawMust(room ? m3_success : m3_errorCapacity, "a scene with room for what touches");
}

void LawGo(m3World* world, const LawSetting* s, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        LawMust(m3World_Step(world, (float)(1.0 / s->hz), s->substeps), "a step");
    }
    AllFinite(world);
    LawHasRoom(world);
}

m3BodyId LawBody(m3World* world, m3BodyType type, m3Pos3 at)
{
    m3BodyDef def = m3DefaultBodyDef();
    def.type = type;
    def.position = at;
    m3BodyId body;
    LawMust(m3CreateBody(world, &def, &body), "a body");
    return body;
}

m3BodyId LawBall(m3World* world, m3Pos3 at, float radius, float friction, float bounce)
{
    m3BodyId body = LawBody(world, m3_dynamicBody, at);
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = friction;
    def.restitution = bounce;
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, radius};
    m3ShapeId shape;
    LawMust(m3CreateSphereShape(world, body, &def, &sphere, &shape), "a ball");
    return body;
}

m3BodyId LawBox(m3World* world, m3BodyType type, m3Pos3 at, m3Vec3 half, float friction)
{
    m3BodyId body = LawBody(world, type, at);
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = friction;
    m3ShapeId shape;
    LawMust(m3CreateBoxShape(world, body, &def, half, &shape), "a box");
    return body;
}

double LawLength(m3Vec3 v)
{
    return sqrt((double)v.x * (double)v.x + (double)v.y * (double)v.y + (double)v.z * (double)v.z);
}

double LawDensity(void)
{
    return (double)m3DefaultShapeDef().density;
}
