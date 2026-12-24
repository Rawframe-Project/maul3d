// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The group of ground_search that asks of long and flat bodies what deep asks
// of balls: whether a step brings one deeper into rough ground than it was. A
// contact at one end turns such a body, so the other end has to be held by a
// contact that did not push yet. The bodies are capsules, boards (boxes),
// six-sided rods (hulls) and bodies of two or three of them.

#include "ground_search_ground.h"

#include <float.h>
#include <math.h>
#include <stdio.h>

enum
{
    BODIES = 24,
    STEPS = 6,
    PARTS = 3,
    MAX_SIDES = 6,
    ALONG = 33 // places along an edge or an axis
};

// A capsule along x (no sides), or a prism along x with a side polygon in y
// and z, which goes around its middle.
typedef struct Part
{
    GroundPoint middle;
    double half; // of its length
    double radius;
    int32_t sides;
    double y[MAX_SIDES];
    double z[MAX_SIDES];
} Part;

typedef struct Long
{
    m3BodyId body;
    Part parts[PARTS];
    int32_t count;
    double reach; // from the middle to the furthest point
    double deep;  // as the step begins
    double worst; // how much deeper one step brought it
    double start; // how deep it was before that step
    int32_t step;
} Long;

// A body's place and axes.
typedef struct Frame
{
    GroundPoint at;
    GroundPoint axis[3];
} Frame;

static Frame FrameOf(m3World* world, m3BodyId body)
{
    const m3Vec3 unit[3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    m3Pos3 p = m3Body_GetPosition(world, body);
    Frame frame;
    frame.at = (GroundPoint){p.x, p.y, p.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        m3Vec3 a = m3Body_GetWorldVector(world, body, unit[k]);
        frame.axis[k] = (GroundPoint){(double)a.x, (double)a.y, (double)a.z};
    }
    return frame;
}

static GroundPoint OnBody(const Frame* f, double x, double y, double z)
{
    return (GroundPoint){f->at.x + x * f->axis[0].x + y * f->axis[1].x + z * f->axis[2].x,
                         f->at.y + x * f->axis[0].y + y * f->axis[1].y + z * f->axis[2].y,
                         f->at.z + x * f->axis[0].z + y * f->axis[1].z + z * f->axis[2].z};
}

static double CapsuleDepth(const RoughGround* ground, const Frame* f, const Part* part)
{
    double deepest = 0.0;
    for (int32_t k = 0; k < ALONG; ++k)
    {
        double t = part->half * (2.0 * k / (ALONG - 1) - 1.0);
        GroundPoint p = OnBody(f, part->middle.x + t, part->middle.y, part->middle.z);
        deepest = fmax(deepest, part->radius - SearchOver(ground, p));
    }
    return deepest;
}

// How deep a place of the ground is in a prism, 0 outside.
static double InPrism(const Frame* f, const Part* part, GroundPoint p)
{
    GroundPoint off = SearchMinus(p, f->at);
    double x = SearchDot(off, f->axis[0]) - part->middle.x;
    double y = SearchDot(off, f->axis[1]) - part->middle.y;
    double z = SearchDot(off, f->axis[2]) - part->middle.z;
    double in = part->half - fabs(x);
    for (int32_t k = 0; k < part->sides && in > 0.0; ++k)
    {
        int32_t next = (k + 1) % part->sides;
        double ey = part->y[next] - part->y[k];
        double ez = part->z[next] - part->z[k];
        double across = ey * (z - part->z[k]) - ez * (y - part->y[k]);
        in = fmin(in, across / sqrt(ey * ey + ez * ez));
    }
    return fmax(in, 0.0);
}

// The prism's edges in the ground.
static double EdgesDepth(const RoughGround* ground, const Frame* f, const Part* part)
{
    double deepest = 0.0;
    for (int32_t k = 0; k < part->sides; ++k)
    {
        int32_t next = (k + 1) % part->sides;
        for (int32_t i = 0; i < ALONG; ++i)
        {
            double t = (double)i / (ALONG - 1);
            double x = part->middle.x + part->half * (2.0 * t - 1.0);
            GroundPoint p = OnBody(f, x, part->middle.y + part->y[k], part->middle.z + part->z[k]);
            deepest = fmax(deepest, SearchUnder(ground, p));
            double y = part->middle.y + (1.0 - t) * part->y[k] + t * part->y[next];
            double z = part->middle.z + (1.0 - t) * part->z[k] + t * part->z[next];
            for (int32_t end = -1; end <= 1; end += 2)
            {
                p = OnBody(f, part->middle.x + end * part->half, y, z);
                deepest = fmax(deepest, SearchUnder(ground, p));
            }
        }
    }
    return deepest;
}

// The ground's edges in the prism.
static double GroundDepth(const RoughGround* ground, const Frame* f, const Part* part)
{
    enum
    {
        PLACES = 8 // of an edge
    };
    double deepest = 0.0;
    for (int32_t i = 0; i < GROUND_CORNERS * GROUND_CORNERS; ++i)
    {
        int32_t x = i % GROUND_CORNERS;
        int32_t z = i / GROUND_CORNERS;
        const int32_t ways[4][2] = {{1, 0}, {0, 1}, {1, 1}, {-1, 1}};
        // The third and fourth are the cells' diagonals: one of them is an edge.
        for (int32_t w = 0; w < 4; ++w)
        {
            int32_t toX = x + ways[w][0];
            int32_t toZ = z + ways[w][1];
            bool even = (x + (w == 3 ? -1 : 0) + z) % 2 == 0;
            if (toX < 0 || toX >= GROUND_CORNERS || toZ >= GROUND_CORNERS || (w == 2 && !even) ||
                (w == 3 && even))
            {
                continue;
            }
            for (int32_t k = 0; k < PLACES; ++k)
            {
                double t = (double)k / PLACES;
                if (ground->kind != GROUND_VOXELS)
                {
                    GroundPoint a = SearchCorner(ground, x, z);
                    GroundPoint b = SearchCorner(ground, toX, toZ);
                    GroundPoint p = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
                                     a.z + t * (b.z - a.z)};
                    deepest = fmax(deepest, InPrism(f, part, p));
                    continue;
                }
                // The top edges of the columns on both sides of it.
                for (int32_t side = 0; side < 2 && w < 2; ++side)
                {
                    int32_t cx = x - (w == 1 ? side : 0);
                    int32_t cz = z - (w == 0 ? side : 0);
                    if (cx >= 0 && cx < GROUND_CELLS && cz >= 0 && cz < GROUND_CELLS)
                    {
                        GroundPoint p = {(x + t * ways[w][0]) * ground->cell,
                                         ground->tops[cz * GROUND_CELLS + cx] * ground->cell,
                                         (z + t * ways[w][1]) * ground->cell};
                        deepest = fmax(deepest, InPrism(f, part, p));
                    }
                }
            }
        }
    }
    return deepest;
}

static double DepthOf(const RoughGround* ground, m3World* world, const Long* body)
{
    Frame f = FrameOf(world, body->body);
    double deepest = 0.0;
    for (int32_t k = 0; k < body->count; ++k)
    {
        const Part* part = &body->parts[k];
        if (part->sides == 0)
        {
            deepest = fmax(deepest, CapsuleDepth(ground, &f, part));
            continue;
        }
        deepest = fmax(deepest, EdgesDepth(ground, &f, part));
        deepest = fmax(deepest, GroundDepth(ground, &f, part));
    }
    return deepest;
}

static Part PickPart(SearchRandom* random, double half)
{
    Part part = {{0.0, 0.0, 0.0}, half, 0.0, 0, {0.0}, {0.0}};
    const double thin = 0.0015; // a shape much thinner has too little inertia
    int32_t kind = SearchPick(random, 3);
    if (kind == 0)
    {
        part.radius = fmax(half * SearchBetween(random, 0.1, 0.4), thin);
        return part;
    }
    double tall = fmax(half * SearchBetween(random, 0.05, 0.3), thin);
    double wide = kind == 1 ? half * SearchBetween(random, 0.2, 1.0) : tall;
    part.sides = kind == 1 ? 4 : 6;
    for (int32_t k = 0; k < part.sides; ++k)
    {
        // Around from +y to +z, so the inside is on one side of every edge.
        const double turns = 6.283185307179586;
        double turn = turns * (k + 0.5) / part.sides;
        part.y[k] = kind == 1 ? copysign(tall, cos(turn)) : tall * cos(turn);
        part.z[k] = kind == 1 ? copysign(wide, sin(turn)) : wide * sin(turn);
    }
    return part;
}

static void AddPart(m3World* world, m3BodyId body, const m3ShapeDef* def, const Part* part)
{
    m3ShapeId id;
    if (part->sides == 0)
    {
        float y = (float)part->middle.y;
        float z = (float)part->middle.z;
        m3Capsule capsule = {{(float)(part->middle.x - part->half), y, z},
                             {(float)(part->middle.x + part->half), y, z},
                             (float)part->radius};
        SearchCheck(m3CreateCapsuleShape(world, body, def, &capsule, &id));
        return;
    }
    if (part->sides == 4 && part->middle.x == 0.0 && part->middle.z == 0.0)
    {
        m3Vec3 half = {(float)part->half, (float)fabs(part->y[0]), (float)fabs(part->z[0])};
        SearchCheck(m3CreateBoxShape(world, body, def, half, &id));
        return;
    }
    m3Vec3 points[2 * MAX_SIDES];
    for (int32_t k = 0; k < 2 * part->sides; ++k)
    {
        double end = k < part->sides ? -part->half : part->half;
        points[k] = (m3Vec3){(float)(part->middle.x + end),
                             (float)(part->middle.y + part->y[k % part->sides]),
                             (float)(part->middle.z + part->z[k % part->sides])};
    }
    SearchCheck(m3CreateHullShape(world, body, def, points, 2 * part->sides, &id));
}

// Sets a body over the ground, up to 18 mm above it and mostly on its way down.
static void AddLong(m3World* world, SearchRandom* random, const RoughGround* ground, double speed,
                    Long* s)
{
    double span = ground->cell * GROUND_CELLS;
    double half = fmin(ground->cell * pow(10.0, SearchBetween(random, 0.1, 1.0)), 0.3 * span);
    s->count = SearchChance(random, 0.6) ? 1 : 2 + SearchPick(random, PARTS - 1);
    s->reach = 1.5 * half;
    for (int32_t k = 0; k < s->count; ++k)
    {
        s->parts[k] = PickPart(random, s->count == 1 ? half : 0.4 * half);
        if (s->count > 1)
        {
            s->parts[k].middle.x = half * (2.0 * k / (s->count - 1) - 1.0) * 0.6;
            s->parts[k].middle.z = half * SearchBetween(random, -0.4, 0.4);
        }
    }
    double turn = SearchBetween(random, -1.5, 1.5);
    double lean = SearchChance(random, 0.5) ? 0.0 : SearchBetween(random, -0.3, 0.3);
    m3Quat yaw = {0.0f, (float)sin(turn), 0.0f, (float)cos(turn)};
    m3Quat pitch = {0.0f, 0.0f, (float)sin(0.5 * lean), (float)cos(0.5 * lean)};
    m3Pos3 at = {span * SearchBetween(random, 0.4, 0.6), 0.0,
                 span * SearchBetween(random, 0.4, 0.6)};
    s->body = SearchBody(world, m3_dynamicBody, at, m3MulQuat(yaw, pitch));
    m3ShapeDef def = SearchLoose();
    def.density = 1000.0f;
    def.friction = SearchChance(random, 0.5) ? 0.0f : 0.6f;
    for (int32_t k = 0; k < s->count; ++k)
    {
        AddPart(world, s->body, &def, &s->parts[k]);
    }
    // The height at which it first touches, and the gap over it.
    double low = 0.0;
    double high = 7.0 * ground->cell + ground->bump + 2.0 * s->reach;
    for (int32_t k = 0; k < 24; ++k)
    {
        at.y = 0.5 * (low + high);
        m3Body_SetTransform(world, s->body, at, m3Body_GetRotation(world, s->body));
        bool touches = DepthOf(ground, world, s) > 1.0e-5;
        low = touches ? at.y : low;
        high = touches ? high : at.y;
    }
    at.y = high + SearchBetween(random, 0.0, 0.018);
    m3Body_SetTransform(world, s->body, at, m3Body_GetRotation(world, s->body));
    m3Vec3 v = {(float)(speed * SearchBetween(random, -0.6, 0.6)),
                (float)(speed * SearchBetween(random, -0.8, 0.1)),
                (float)(speed * SearchBetween(random, -0.6, 0.6))};
    m3Body_SetLinearVelocity(world, s->body, v);
    double spin = SearchChance(random, 0.5) ? 0.3 * speed / s->reach : 0.0;
    m3Body_SetAngularVelocity(world, s->body,
                              (m3Vec3){(float)(spin * SearchBetween(random, -1.0, 1.0)),
                                       (float)(spin * SearchBetween(random, -1.0, 1.0)),
                                       (float)(spin * SearchBetween(random, -1.0, 1.0))});
    s->deep = DepthOf(ground, world, s);
    s->worst = 0.0;
    s->start = 0.0;
    s->step = 0;
}

// How far a step can bring any part of a body, with what gravity adds.
static double WayOf(m3World* world, const Long* s)
{
    m3Vec3 v = m3Body_GetLinearVelocity(world, s->body);
    m3Vec3 w = m3Body_GetAngularVelocity(world, s->body);
    double speed = sqrt((double)(v.x * v.x + v.y * v.y + v.z * v.z)) + 10.0 / 60.0;
    double spin = s->reach * sqrt((double)(w.x * w.x + w.y * w.y + w.z * w.z));
    return (speed + spin) / 60.0;
}

void SearchLong(SearchTally* tally, uint64_t seed, int32_t scene)
{
    // Where one end is stopped the other goes on at up to one and a half
    // times its speed: this way becomes a contact's 2 cm then.
    const double reach = 0.013;
    static RoughGround ground;
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 7300000u);
    SearchPickGround(&random, scene, &ground);
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 1;
    def.shapeCapacity = PARTS * BODIES + 1;
    def.voxelCapacity = 1;
    m3World* world = SearchWorld(&def);
    SearchMakeGround(world, &random, &ground);
    double speed = SearchBetween(&random, 0.1, 0.7);
    Long bodies[BODIES];
    for (int32_t i = 0; i < BODIES; ++i)
    {
        AddLong(world, &random, &ground, speed, &bodies[i]);
    }
    for (int32_t step = 0; step < STEPS; ++step)
    {
        bool within[BODIES];
        for (int32_t i = 0; i < BODIES; ++i)
        {
            within[i] = WayOf(world, &bodies[i]) < reach;
        }
        SearchSteps(world, 1);
        for (int32_t i = 0; i < BODIES; ++i)
        {
            Long* s = &bodies[i];
            double now = DepthOf(&ground, world, s);
            if (within[i] && now - s->deep > s->worst)
            {
                s->worst = now - s->deep;
                s->start = s->deep;
                s->step = step;
            }
            s->deep = now;
        }
    }
    for (int32_t i = 0; i < BODIES; ++i)
    {
        const Long* s = &bodies[i];
        SearchCount(tally, s->worst / 0.002, s->worst > 0.01,
                    "scene %d body %d: %.1f mm deeper after step %d, %.1f mm deep before; %c, "
                    "cells of %.2f, bumps of %.3f, %d parts, sides %d %d %d, %.3f long",
                    scene, i, 1e3 * s->worst, s->step, 1e3 * s->start, "mfv"[ground.kind],
                    ground.cell, ground.bump, s->count, s->parts[0].sides,
                    s->count > 1 ? s->parts[1].sides : -1, s->count > 2 ? s->parts[2].sides : -1,
                    2.0 * s->reach / 1.5);
    }
    m3DestroyWorld(world);
}
