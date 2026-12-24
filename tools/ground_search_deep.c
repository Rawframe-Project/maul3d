// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The group of ground_search that asks whether a step holds what it could
// hold. Its bodies are so slow that all they can meet in a step lies within a
// contact's reach as it begins, so none may be deeper in the ground at the
// end than at the start. How deep one is, is computed here, from the ground's
// own triangles and columns.

#include "ground_search.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum
{
    BODIES = 40,
    STEPS = 6,
    CELLS = 16, // of a side
    CORNERS = CELLS + 1,
    ALONG = 17 // places along a capsule's axis
};

typedef enum DeepKind
{
    DEEP_MESH,
    DEEP_FIELD,
    DEEP_VOXELS,
    DEEP_KINDS
} DeepKind;

// Ground of square cells. A mesh and a field have a height at every corner,
// voxels a whole number of cells in every column.
typedef struct Deep
{
    DeepKind kind;
    double cell;
    double bump;
    float heights[CORNERS * CORNERS];
    int32_t tops[CELLS * CELLS];
} Deep;

typedef struct Point
{
    double x;
    double y;
    double z;
} Point;

static Point Minus(Point a, Point b)
{
    return (Point){a.x - b.x, a.y - b.y, a.z - b.z};
}

static Point Along(Point a, Point way, double t)
{
    return (Point){a.x + t * way.x, a.y + t * way.y, a.z + t * way.z};
}

static double Dot(Point a, Point b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double ToSegment(Point p, Point a, Point b)
{
    Point way = Minus(b, a);
    double t = fmin(fmax(Dot(Minus(p, a), way) / Dot(way, way), 0.0), 1.0);
    Point off = Minus(p, Along(a, way, t));
    return sqrt(Dot(off, off));
}

static double ToTriangle(Point p, const Point t[3])
{
    double nearest = DBL_MAX;
    Point u = Minus(t[1], t[0]);
    Point v = Minus(t[2], t[0]);
    Point n = {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
    double inside = 1.0;
    for (int32_t k = 0; k < 3; ++k)
    {
        Point a = t[k];
        Point b = t[(k + 1) % 3];
        nearest = fmin(nearest, ToSegment(p, a, b));
        Point e = Minus(b, a);
        Point o = Minus(p, a);
        Point c = {e.y * o.z - e.z * o.y, e.z * o.x - e.x * o.z, e.x * o.y - e.y * o.x};
        inside = Dot(c, n) < 0.0 ? 0.0 : inside;
    }
    return inside > 0.0 ? fabs(Dot(Minus(p, t[0]), n)) / sqrt(Dot(n, n)) : nearest;
}

static Point Corner(const Deep* deep, int32_t x, int32_t z)
{
    return (Point){x * deep->cell, (double)deep->heights[z * CORNERS + x], z * deep->cell};
}

// A cell's two triangles. The library splits a field's cells so too.
static void CellTriangles(int32_t x, int32_t z, int32_t corners[6][2])
{
    const int32_t even[6][2] = {{0, 0}, {1, 1}, {1, 0}, {0, 0}, {0, 1}, {1, 1}};
    const int32_t odd[6][2] = {{1, 0}, {0, 0}, {0, 1}, {1, 0}, {0, 1}, {1, 1}};
    for (int32_t k = 0; k < 6; ++k)
    {
        const int32_t* from = (x + z) % 2 == 0 ? even[k] : odd[k];
        corners[k][0] = x + from[0];
        corners[k][1] = z + from[1];
    }
}

// How far a place over the ground is from it, less than none below it.
static double OverTriangles(const Deep* deep, Point p)
{
    double nearest = DBL_MAX;
    double surface = -DBL_MAX;
    for (int32_t i = 0; i < 2 * CELLS * CELLS; ++i)
    {
        int32_t corners[6][2];
        int32_t cell = i / 2;
        CellTriangles(cell % CELLS, cell / CELLS, corners);
        Point t[3];
        for (int32_t k = 0; k < 3; ++k)
        {
            const int32_t* c = corners[3 * (i % 2) + k];
            t[k] = Corner(deep, c[0], c[1]);
        }
        nearest = fmin(nearest, ToTriangle(p, t));
        // The height of the triangle's plane at p, where p is over it.
        double d = (t[1].z - t[2].z) * (t[0].x - t[2].x) + (t[2].x - t[1].x) * (t[0].z - t[2].z);
        double a = ((t[1].z - t[2].z) * (p.x - t[2].x) + (t[2].x - t[1].x) * (p.z - t[2].z)) / d;
        double b = ((t[2].z - t[0].z) * (p.x - t[2].x) + (t[0].x - t[2].x) * (p.z - t[2].z)) / d;
        if (a >= 0.0 && b >= 0.0 && a + b <= 1.0)
        {
            surface = a * t[0].y + b * t[1].y + (1.0 - a - b) * t[2].y;
        }
    }
    return p.y < surface ? -nearest : nearest;
}

static double OverColumns(const Deep* deep, Point p)
{
    double nearest = DBL_MAX;
    for (int32_t i = 0; i < CELLS * CELLS; ++i)
    {
        double x0 = (i % CELLS) * deep->cell;
        double z0 = (double)(i / CELLS) * deep->cell;
        double top = deep->tops[i] * deep->cell;
        double x = fmax(fmax(x0 - p.x, p.x - x0 - deep->cell), 0.0);
        double z = fmax(fmax(z0 - p.z, p.z - z0 - deep->cell), 0.0);
        double y = p.y - top;
        double away = y > 0.0 ? sqrt(x * x + y * y + z * z) : sqrt(x * x + z * z);
        // Inside a column the way up tells enough.
        nearest = fmin(nearest, away > 0.0 ? away : y);
    }
    return nearest;
}

// How deep a ball or a capsule is in the ground, less than none above it.
static double DepthOf(const Deep* deep, m3World* world, m3BodyId body, double radius, double length)
{
    m3Pos3 at = m3Body_GetPosition(world, body);
    m3Vec3 axis = m3Body_GetWorldVector(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    double deepest = -DBL_MAX;
    int32_t places = length > 0.0 ? ALONG : 1;
    for (int32_t k = 0; k < places; ++k)
    {
        double t = places > 1 ? length * (2.0 * k / (ALONG - 1) - 1.0) : 0.0;
        Point p = {at.x + t * (double)axis.x, at.y + t * (double)axis.y, at.z + t * (double)axis.z};
        double over = deep->kind == DEEP_VOXELS ? OverColumns(deep, p) : OverTriangles(deep, p);
        deepest = fmax(deepest, radius - over);
    }
    return deepest;
}

static void MakeGround(m3World* world, SearchRandom* random, Deep* deep)
{
    m3BodyId ground =
        SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId id;
    bool ridges = SearchChance(random, 0.5);
    double row[CORNERS];
    for (int32_t x = 0; x < CORNERS; ++x)
    {
        row[x] = SearchChance(random, 0.5) ? (x % 2) * deep->bump
                                           : SearchBetween(random, 0.0, deep->bump);
    }
    for (int32_t i = 0; i < CORNERS * CORNERS; ++i)
    {
        double height = ridges ? row[i % CORNERS] : SearchBetween(random, 0.0, deep->bump);
        deep->heights[i] = (float)height;
    }
    if (deep->kind == DEEP_VOXELS)
    {
        static uint8_t cells[4096];
        memset(cells, 0, sizeof(cells));
        int32_t tops[CELLS];
        for (int32_t x = 0; x < CELLS; ++x)
        {
            tops[x] = 4 + SearchPick(random, 3);
        }
        for (int32_t i = 0; i < CELLS * CELLS; ++i)
        {
            deep->tops[i] = ridges ? tops[i % CELLS] : 4 + SearchPick(random, 3);
            for (int32_t y = 0; y < deep->tops[i]; ++y)
            {
                cells[i % CELLS + 16 * y + 256 * (i / CELLS)] = 1;
            }
        }
        SearchCheck(
            m3CreateVoxelChunkShape(world, ground, &def, cells, NULL, (float)deep->cell, &id));
        return;
    }
    if (deep->kind == DEEP_FIELD)
    {
        SearchCheck(m3CreateHeightFieldShape(world, ground, &def, deep->heights, CORNERS, CORNERS,
                                             (float)deep->cell, &id));
        return;
    }
    m3Vec3 vertices[CORNERS * CORNERS];
    uint16_t indices[6 * CELLS * CELLS];
    for (int32_t i = 0; i < CORNERS * CORNERS; ++i)
    {
        Point p = Corner(deep, i % CORNERS, i / CORNERS);
        vertices[i] = (m3Vec3){(float)p.x, (float)p.y, (float)p.z};
    }
    for (int32_t i = 0; i < CELLS * CELLS; ++i)
    {
        int32_t corners[6][2];
        CellTriangles(i % CELLS, i / CELLS, corners);
        for (int32_t k = 0; k < 6; ++k)
        {
            indices[6 * i + k] = (uint16_t)(corners[k][1] * CORNERS + corners[k][0]);
        }
    }
    SearchCheck(m3CreateMeshShape(world, ground, &def, vertices, CORNERS * CORNERS, indices,
                                  2 * CELLS * CELLS, &id));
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
static void AddSlow(m3World* world, SearchRandom* random, const Deep* deep, double speed, Slow* s)
{
    double span = deep->cell * CELLS;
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
    static const double sizes[4] = {0.01, 0.03, 0.1, 0.3};
    static Deep deep;
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 6100000u);
    deep.kind = (DeepKind)(scene % DEEP_KINDS);
    deep.cell = sizes[SearchPick(&random, 4)];
    deep.bump = deep.cell * SearchBetween(&random, 0.02, 1.2);
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 1;
    def.shapeCapacity = BODIES + 1;
    def.voxelCapacity = 1;
    m3World* world = SearchWorld(&def);
    MakeGround(world, &random, &deep);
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
