// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "ground_search_ground.h"

#include <float.h>
#include <math.h>
#include <string.h>

GroundPoint SearchMinus(GroundPoint a, GroundPoint b)
{
    return (GroundPoint){a.x - b.x, a.y - b.y, a.z - b.z};
}

static GroundPoint Along(GroundPoint a, GroundPoint way, double t)
{
    return (GroundPoint){a.x + t * way.x, a.y + t * way.y, a.z + t * way.z};
}

double SearchDot(GroundPoint a, GroundPoint b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double ToSegment(GroundPoint p, GroundPoint a, GroundPoint b)
{
    GroundPoint way = SearchMinus(b, a);
    double t = fmin(fmax(SearchDot(SearchMinus(p, a), way) / SearchDot(way, way), 0.0), 1.0);
    GroundPoint off = SearchMinus(p, Along(a, way, t));
    return sqrt(SearchDot(off, off));
}

static double ToTriangle(GroundPoint p, const GroundPoint t[3])
{
    double nearest = DBL_MAX;
    GroundPoint u = SearchMinus(t[1], t[0]);
    GroundPoint v = SearchMinus(t[2], t[0]);
    GroundPoint n = {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
    double inside = 1.0;
    for (int32_t k = 0; k < 3; ++k)
    {
        GroundPoint a = t[k];
        GroundPoint b = t[(k + 1) % 3];
        nearest = fmin(nearest, ToSegment(p, a, b));
        GroundPoint e = SearchMinus(b, a);
        GroundPoint o = SearchMinus(p, a);
        GroundPoint c = {e.y * o.z - e.z * o.y, e.z * o.x - e.x * o.z, e.x * o.y - e.y * o.x};
        inside = SearchDot(c, n) < 0.0 ? 0.0 : inside;
    }
    return inside > 0.0 ? fabs(SearchDot(SearchMinus(p, t[0]), n)) / sqrt(SearchDot(n, n))
                        : nearest;
}

GroundPoint SearchCorner(const RoughGround* ground, int32_t x, int32_t z)
{
    return (GroundPoint){x * ground->cell, (double)ground->heights[z * GROUND_CORNERS + x],
                         z * ground->cell};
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

// One of the ground's triangles, two for each cell.
static void TriangleOf(const RoughGround* ground, int32_t index, GroundPoint t[3])
{
    int32_t corners[6][2];
    int32_t cell = index / 2;
    CellTriangles(cell % GROUND_CELLS, cell / GROUND_CELLS, corners);
    for (int32_t k = 0; k < 3; ++k)
    {
        const int32_t* c = corners[3 * (index % 2) + k];
        t[k] = SearchCorner(ground, c[0], c[1]);
    }
}

// The height of a triangle at a place, false where the place is not over it.
static bool HeightOver(const GroundPoint t[3], GroundPoint p, double* height)
{
    double d = (t[1].z - t[2].z) * (t[0].x - t[2].x) + (t[2].x - t[1].x) * (t[0].z - t[2].z);
    double a = ((t[1].z - t[2].z) * (p.x - t[2].x) + (t[2].x - t[1].x) * (p.z - t[2].z)) / d;
    double b = ((t[2].z - t[0].z) * (p.x - t[2].x) + (t[0].x - t[2].x) * (p.z - t[2].z)) / d;
    *height = a * t[0].y + b * t[1].y + (1.0 - a - b) * t[2].y;
    return a >= 0.0 && b >= 0.0 && a + b <= 1.0;
}

// How far a place over the ground is from it, less than none below it.
static double OverTriangles(const RoughGround* ground, GroundPoint p)
{
    double nearest = DBL_MAX;
    double surface = -DBL_MAX;
    for (int32_t i = 0; i < 2 * GROUND_CELLS * GROUND_CELLS; ++i)
    {
        GroundPoint t[3];
        double height;
        TriangleOf(ground, i, t);
        nearest = fmin(nearest, ToTriangle(p, t));
        surface = HeightOver(t, p, &height) ? height : surface;
    }
    return p.y < surface ? -nearest : nearest;
}

static double OverColumns(const RoughGround* ground, GroundPoint p)
{
    double nearest = DBL_MAX;
    for (int32_t i = 0; i < GROUND_CELLS * GROUND_CELLS; ++i)
    {
        double x0 = (i % GROUND_CELLS) * ground->cell;
        double z0 = (double)(i / GROUND_CELLS) * ground->cell;
        double top = ground->tops[i] * ground->cell;
        double x = fmax(fmax(x0 - p.x, p.x - x0 - ground->cell), 0.0);
        double z = fmax(fmax(z0 - p.z, p.z - z0 - ground->cell), 0.0);
        double y = p.y - top;
        double away = y > 0.0 ? sqrt(x * x + y * y + z * z) : sqrt(x * x + z * z);
        // Inside a column the way up tells enough.
        nearest = fmin(nearest, away > 0.0 ? away : y);
    }
    return nearest;
}

static double UnderColumns(const RoughGround* ground, GroundPoint p)
{
    int32_t x = (int32_t)floor(p.x / ground->cell);
    int32_t z = (int32_t)floor(p.z / ground->cell);
    if (x < 0 || x >= GROUND_CELLS || z < 0 || z >= GROUND_CELLS)
    {
        return 0.0;
    }
    double under = ground->tops[z * GROUND_CELLS + x] * ground->cell - p.y;
    const int32_t beside[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    double inX = p.x - x * ground->cell;
    double inZ = p.z - z * ground->cell;
    const double out[4] = {inX, ground->cell - inX, inZ, ground->cell - inZ};
    for (int32_t k = 0; k < 4 && under > 0.0; ++k)
    {
        int32_t bx = x + beside[k][0];
        int32_t bz = z + beside[k][1];
        bool inside = bx >= 0 && bx < GROUND_CELLS && bz >= 0 && bz < GROUND_CELLS;
        double top = inside ? ground->tops[bz * GROUND_CELLS + bx] * ground->cell : 0.0;
        under = p.y >= top ? fmin(under, out[k]) : under;
    }
    return fmax(under, 0.0);
}

static double UnderTriangles(const RoughGround* ground, GroundPoint p)
{
    int32_t x = (int32_t)floor(p.x / ground->cell);
    int32_t z = (int32_t)floor(p.z / ground->cell);
    double nearest = DBL_MAX;
    bool below = false;
    if (p.y >= ground->bump)
    {
        return 0.0;
    }
    for (int32_t cz = z - 1; cz <= z + 1; ++cz)
    {
        for (int32_t cx = x - 1; cx <= x + 1; ++cx)
        {
            if (cx < 0 || cx >= GROUND_CELLS || cz < 0 || cz >= GROUND_CELLS)
            {
                continue;
            }
            for (int32_t half = 0; half < 2; ++half)
            {
                GroundPoint t[3];
                double height;
                TriangleOf(ground, 2 * (cz * GROUND_CELLS + cx) + half, t);
                nearest = fmin(nearest, ToTriangle(p, t));
                below = below || (HeightOver(t, p, &height) && p.y < height);
            }
        }
    }
    return below ? nearest : 0.0;
}

double SearchUnder(const RoughGround* ground, GroundPoint p)
{
    return ground->kind == GROUND_VOXELS ? UnderColumns(ground, p) : UnderTriangles(ground, p);
}

double SearchOver(const RoughGround* ground, GroundPoint p)
{
    return ground->kind == GROUND_VOXELS ? OverColumns(ground, p) : OverTriangles(ground, p);
}

void SearchPickGround(SearchRandom* random, int32_t scene, RoughGround* ground)
{
    static const double sizes[4] = {0.01, 0.03, 0.1, 0.3};
    ground->kind = (GroundKind)(scene % GROUND_KINDS);
    ground->cell = sizes[SearchPick(random, 4)];
    ground->bump = ground->cell * SearchBetween(random, 0.02, 1.2);
}

void SearchMakeGround(m3World* world, SearchRandom* random, RoughGround* ground)
{
    m3BodyId body =
        SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId id;
    bool ridges = SearchChance(random, 0.5);
    double row[GROUND_CORNERS];
    for (int32_t x = 0; x < GROUND_CORNERS; ++x)
    {
        row[x] = SearchChance(random, 0.5) ? (x % 2) * ground->bump
                                           : SearchBetween(random, 0.0, ground->bump);
    }
    for (int32_t i = 0; i < GROUND_CORNERS * GROUND_CORNERS; ++i)
    {
        double height = ridges ? row[i % GROUND_CORNERS] : SearchBetween(random, 0.0, ground->bump);
        ground->heights[i] = (float)height;
    }
    if (ground->kind == GROUND_VOXELS)
    {
        static uint8_t cells[4096];
        memset(cells, 0, sizeof(cells));
        int32_t tops[GROUND_CELLS];
        for (int32_t x = 0; x < GROUND_CELLS; ++x)
        {
            tops[x] = 4 + SearchPick(random, 3);
        }
        for (int32_t i = 0; i < GROUND_CELLS * GROUND_CELLS; ++i)
        {
            ground->tops[i] = ridges ? tops[i % GROUND_CELLS] : 4 + SearchPick(random, 3);
            for (int32_t y = 0; y < ground->tops[i]; ++y)
            {
                cells[i % GROUND_CELLS + 16 * y + 256 * (i / GROUND_CELLS)] = 1;
            }
        }
        SearchCheck(
            m3CreateVoxelChunkShape(world, body, &def, cells, NULL, (float)ground->cell, &id));
        return;
    }
    if (ground->kind == GROUND_FIELD)
    {
        SearchCheck(m3CreateHeightFieldShape(world, body, &def, ground->heights, GROUND_CORNERS,
                                             GROUND_CORNERS, (float)ground->cell, &id));
        return;
    }
    m3Vec3 vertices[GROUND_CORNERS * GROUND_CORNERS];
    uint16_t indices[6 * GROUND_CELLS * GROUND_CELLS];
    for (int32_t i = 0; i < GROUND_CORNERS * GROUND_CORNERS; ++i)
    {
        GroundPoint p = SearchCorner(ground, i % GROUND_CORNERS, i / GROUND_CORNERS);
        vertices[i] = (m3Vec3){(float)p.x, (float)p.y, (float)p.z};
    }
    for (int32_t i = 0; i < GROUND_CELLS * GROUND_CELLS; ++i)
    {
        int32_t corners[6][2];
        CellTriangles(i % GROUND_CELLS, i / GROUND_CELLS, corners);
        for (int32_t k = 0; k < 6; ++k)
        {
            indices[6 * i + k] = (uint16_t)(corners[k][1] * GROUND_CORNERS + corners[k][0]);
        }
    }
    SearchCheck(m3CreateMeshShape(world, body, &def, vertices, GROUND_CORNERS * GROUND_CORNERS,
                                  indices, 2 * GROUND_CELLS * GROUND_CELLS, &id));
}
