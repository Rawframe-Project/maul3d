// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The groups of ground_search on voxel ground: floors that are hollow below,
// pits, and whole ground that a body is put into. The chunks lie side by side
// both ways, on one body or each on its own, so that bodies meet their
// borders and corners. Cells are 10, 25 or 100 cm wide, and a body has a
// radius of a fifth of a cell to ten cells.

#include "ground_search.h"

#include <math.h>
#include <string.h>

#define CHUNK    16 // cells a side
#define MAX_SIDE 96 // cells of a ground along x and z
#define MAX_HIGH 48

static const m3Quat s_upright = {0.0f, 0.0f, 0.0f, 1.0f};
static const char* const s_kinds[] = {"ball", "capsule", "crate", "plank", "cylinder"};

// The cells of a ground, x fastest, then y.
typedef struct Cells
{
    int32_t x;
    int32_t y;
    int32_t z;
    uint8_t filled[MAX_SIDE * MAX_HIGH * MAX_SIDE];
} Cells;

static Cells s_cells;
static double s_cell; // the width of one

static uint8_t* CellAt(int32_t x, int32_t y, int32_t z)
{
    return &s_cells.filled[x + s_cells.x * (y + s_cells.y * z)];
}

static void PickCell(SearchRandom* random)
{
    static const float widths[3] = {0.1f, 0.25f, 1.0f};
    s_cell = (double)widths[SearchPick(random, 3)];
}

// A body's radius: a fifth of a cell and up to a number of cells, and 1 cm at
// least.
static double PickRadius(SearchRandom* random, double most)
{
    return fmax(s_cell * 0.2 * pow(5.0 * most, SearchBetween(random, 0.0, 1.0)), 0.01);
}

static void FillGround(int32_t chunksX, int32_t chunksY, int32_t chunksZ, int32_t top)
{
    s_cells.x = CHUNK * chunksX;
    s_cells.y = CHUNK * chunksY;
    s_cells.z = CHUNK * chunksZ;
    for (int32_t z = 0; z < s_cells.z; ++z)
    {
        for (int32_t y = 0; y < s_cells.y; ++y)
        {
            memset(CellAt(0, y, z), y < top ? 1 : 0, (size_t)s_cells.x);
        }
    }
}

// One shape for each chunk, on one body or each on its own. A tenth of a
// meter is no float, so chunks of such cells weld only on bodies of their
// own (docs/user/destruction.md).
static m3World* GroundWorld(bool apart)
{
    apart = apart || s_cell < 0.2;
    int32_t count = s_cells.x * s_cells.y * s_cells.z / (CHUNK * CHUNK * CHUNK);
    m3WorldDef def = m3DefaultWorldDef();
    def.voxelCapacity = count;
    m3World* world = SearchWorld(&def);
    m3BodyId body = SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, s_upright);
    static uint8_t chunk[CHUNK * CHUNK * CHUNK];
    for (int32_t z = 0; z < s_cells.z; z += CHUNK)
    {
        for (int32_t y = 0; y < s_cells.y; y += CHUNK)
        {
            for (int32_t x = 0; x < s_cells.x; x += CHUNK)
            {
                for (int32_t i = 0; i < CHUNK * CHUNK; ++i)
                {
                    memcpy(&chunk[CHUNK * i], CellAt(x, y + i % CHUNK, z + i / CHUNK), CHUNK);
                }
                m3ShapeDef def2 = m3DefaultShapeDef();
                m3Pos3 at = {s_cell * x, s_cell * y, s_cell * z};
                if (apart)
                {
                    body = SearchBody(world, m3_staticBody, at, s_upright);
                }
                else
                {
                    def2.localPosition = (m3Vec3){(float)at.x, (float)at.y, (float)at.z};
                }
                m3ShapeId id;
                SearchCheck(
                    m3CreateVoxelChunkShape(world, body, &def2, chunk, NULL, (float)s_cell, &id));
            }
        }
    }
    return world;
}

typedef struct Loose
{
    int32_t kind;
    double radius;
    double height; // from its middle to the ground it lies on
    m3Pos3 start;
    m3BodyId body;
} Loose;

// The farthest a kind reaches to the side, for a radius of one.
static double WidthOf(int32_t kind)
{
    return kind == 1 ? 2.2 : kind == 3 ? 1.8 : 1.0;
}

static void PickLoose(Loose* loose, int32_t kind, double radius)
{
    loose->kind = kind;
    loose->radius = radius;
    loose->height = kind == 3 ? 0.3 * radius : kind == 4 ? 0.8 * radius : radius;
}

static void AddLoose(m3World* world, Loose* loose, m3Pos3 at, m3Quat turn, float friction)
{
    loose->start = at;
    loose->body = SearchBody(world, m3_dynamicBody, at, turn);
    m3ShapeDef def = SearchLoose();
    def.friction = friction;
    float r = (float)loose->radius;
    float h = (float)loose->height;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, r};
    m3Capsule capsule = {{-1.2f * r, 0.0f, 0.0f}, {1.2f * r, 0.0f, 0.0f}, r};
    m3Cylinder cylinder = {{0.0f, -h, 0.0f}, {0.0f, h, 0.0f}, r};
    m3Vec3 half = {loose->kind == 3 ? 1.8f * r : r, h, r};
    m3ShapeId id;
    switch (loose->kind)
    {
    case 0:
        SearchCheck(m3CreateSphereShape(world, loose->body, &def, &ball, &id));
        break;
    case 1:
        SearchCheck(m3CreateCapsuleShape(world, loose->body, &def, &capsule, &id));
        break;
    case 4:
        SearchCheck(m3CreateCylinderShape(world, loose->body, &def, &cylinder, 12, &id));
        break;
    default:
        SearchCheck(m3CreateBoxShape(world, loose->body, &def, half, &id));
        break;
    }
}

static m3Quat AboutUp(double turn)
{
    return (m3Quat){0.0f, (float)sin(0.5 * turn), 0.0f, (float)cos(0.5 * turn)};
}

// Where the middle of a body goes along one axis, in cells: near a border of
// two chunks or anywhere, with all of the body over the ground.
static double PlaceOver(SearchRandom* random, const Loose* loose)
{
    double reach = 2.2 * loose->radius / s_cell + 1.0;
    double at = SearchBetween(random, reach, s_cells.x - reach);
    if (SearchChance(random, 0.6))
    {
        double near = 1.5 * fmax(loose->radius / s_cell, 1.0);
        at = CHUNK * (1 + SearchPick(random, s_cells.x / CHUNK - 1));
        at += SearchBetween(random, -near, near);
    }
    return fmin(fmax(at, reach), s_cells.x - reach);
}

// Leaves each chunk of a floor one to all of its layers from the top down.
static void ThinOut(SearchRandom* random, int32_t top)
{
    for (int32_t i = 0; i < s_cells.x * s_cells.z / (CHUNK * CHUNK); ++i)
    {
        int32_t firstX = CHUNK * (i % (s_cells.x / CHUNK));
        int32_t firstZ = CHUNK * (i / (s_cells.x / CHUNK));
        int32_t empty = SearchPick(random, top);
        for (int32_t k = 0; k < CHUNK * empty; ++k)
        {
            memset(CellAt(firstX, k % empty, firstZ + k / empty), 0, CHUNK);
        }
    }
}

// Takes cells out of a floor below its top layer: single ones, tunnels, one
// large room, or whole layers of each chunk.
static const char* Hollow(SearchRandom* random, int32_t pattern, int32_t top)
{
    static const char* const names[] = {"random cells", "tunnels", "a room",
                                        "chunks of all depths"};
    double share = SearchBetween(random, 0.1, 0.7);
    for (int32_t z = 0; z < s_cells.z; ++z)
    {
        for (int32_t y = 0; y < top - 1; ++y)
        {
            for (int32_t x = 0; x < s_cells.x; ++x)
            {
                bool room = x > 1 && x < s_cells.x - 2 && z > 1 && z < s_cells.z - 2;
                bool empty = pattern == 0 ? SearchChance(random, share) : pattern == 2 && room;
                *CellAt(x, y, z) = empty ? 0 : 1;
            }
        }
    }
    for (int32_t t = 0; pattern == 1 && t < 12; ++t)
    {
        bool alongX = SearchChance(random, 0.5);
        int32_t at = SearchPick(random, alongX ? s_cells.z : s_cells.x);
        int32_t y = SearchPick(random, top - 1);
        int32_t half = SearchPick(random, 2);
        for (int32_t z = 0; z < s_cells.z; ++z)
        {
            for (int32_t x = 0; x < s_cells.x; ++x)
            {
                int32_t off = (alongX ? z : x) - at;
                *CellAt(x, y, z) = off >= -half && off <= half ? 0 : *CellAt(x, y, z);
            }
        }
    }
    if (pattern == 3)
    {
        ThinOut(random, top);
    }
    return names[pattern];
}

// A body set down on a level floor lies where it was put, however hollow the
// floor is below its top layer.
void SearchCavities(SearchTally* tally, uint64_t seed, int32_t scene)
{
    enum
    {
        COUNT = 24
    };
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 2500000u);
    int32_t top = 3 + SearchPick(&random, 4);
    PickCell(&random);
    FillGround(4, 1, 4, top);
    const char* pattern = Hollow(&random, scene % 4, top);
    m3World* world = GroundWorld(scene / 4 % 2 != 0);
    Loose bodies[COUNT];
    for (int32_t i = 0; i < COUNT; ++i)
    {
        PickLoose(&bodies[i], i % 5, PickRadius(&random, 10.0));
        double x = s_cell * PlaceOver(&random, &bodies[i]);
        m3Pos3 at = {x, s_cell * top + bodies[i].height + 0.002,
                     s_cell * PlaceOver(&random, &bodies[i])};
        AddLoose(world, &bodies[i], at, AboutUp(SearchBetween(&random, 0.0, 3.0)), 0.6f);
    }
    SearchSteps(world, 180);
    for (int32_t i = 0; i < COUNT; ++i)
    {
        const Loose* b = &bodies[i];
        m3Pos3 at = m3Body_GetPosition(world, b->body);
        double sunk = s_cell * top + b->height - at.y;
        double moved = hypot(at.x - b->start.x, at.z - b->start.z);
        SearchCount(tally, SearchMost(fabs(sunk) / 0.01, moved / 0.02), !(fabs(sunk) <= 0.1),
                    "scene %d %s %d: sunk %.0f mm, moved %.0f mm; radius %.3f at %.3f %.3f over "
                    "%s, cells of %.2f",
                    scene, s_kinds[b->kind], i, 1e3 * sunk, 1e3 * moved, b->radius, b->start.x,
                    b->start.z, pattern, s_cell);
    }
    m3DestroyWorld(world);
}

// Takes blocks of up to 8 cells a side out of a floor below its top layer,
// and digs narrow pits beside the borders. What is left are large boxes that
// cover each other in part.
static void TakeBlocks(SearchRandom* random, int32_t top)
{
    for (int32_t i = 0; i < 160; ++i)
    {
        int32_t x = SearchPick(random, s_cells.x);
        int32_t y = SearchPick(random, top - 1);
        int32_t z = SearchPick(random, s_cells.z);
        int32_t wide = 1 + SearchPick(random, 8);
        int32_t deep = 1 + SearchPick(random, 8);
        for (int32_t k = 0; k < wide * deep; ++k)
        {
            if (x + k % wide < s_cells.x && z + k / wide < s_cells.z)
            {
                *CellAt(x + k % wide, y, z + k / wide) = 0;
            }
        }
    }
    for (int32_t i = 0; i < 200; ++i)
    {
        int32_t border = CHUNK * (1 + SearchPick(random, s_cells.x / CHUNK - 1));
        int32_t beside = border - 3 + SearchPick(random, 6);
        int32_t along = SearchPick(random, s_cells.x);
        for (int32_t y = SearchPick(random, top); y < top; ++y)
        {
            *(i % 2 == 0 ? CellAt(beside, y, along) : CellAt(along, y, beside)) = 0;
        }
    }
}

// Closes the pits in the 3 x 3 cells around a place.
static void CloseAround(double x, double z, int32_t top)
{
    for (int32_t k = 0; k < 9; ++k)
    {
        *CellAt((int32_t)(x / s_cell) - 1 + k % 3, top - 1, (int32_t)(z / s_cell) - 1 + k / 3) = 1;
    }
}

static m3Quat After(m3Quat first, m3Quat then)
{
    m3Vec3 a = {then.x, then.y, then.z};
    m3Vec3 b = {first.x, first.y, first.z};
    m3Quat q = {then.w * b.x + first.w * a.x + a.y * b.z - a.z * b.y,
                then.w * b.y + first.w * a.y + a.z * b.x - a.x * b.z,
                then.w * b.z + first.w * a.z + a.x * b.y - a.y * b.x,
                then.w * first.w - a.x * b.x - a.y * b.y - a.z * b.z};
    return q;
}

// From a body's middle to its lowest point, or to the middle of its lowest
// edge or face. A cylinder of twelve sides counts as round, with the radius
// that its sides are away from its middle.
static m3Pos3 LowestOf(const Loose* loose, m3Quat q)
{
    double x = (double)q.x;
    double y = (double)q.y;
    double z = (double)q.z;
    double w = (double)q.w;
    const double sides[3][3] = {
        {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y)},
        {2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)},
        {2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)}};
    double r = loose->radius;
    const double box[3] = {loose->kind == 3 ? 1.8 * r : r, loose->height, r};
    const double core[3] = {1.2 * r, 0.0, 0.0};
    if (loose->kind == 0)
    {
        return (m3Pos3){0.0, -r, 0.0};
    }
    if (loose->kind == 4)
    {
        double up = fmin(fabs(sides[1][1]), 1.0);
        return (m3Pos3){0.0, -loose->height * up - 0.9659 * r * sqrt(1.0 - up * up), 0.0};
    }
    m3Pos3 low = {0.0, loose->kind == 1 ? -r : 0.0, 0.0};
    for (int32_t i = 0; i < 3; ++i)
    {
        double half = loose->kind == 1 ? core[i] : box[i];
        double down = fabs(sides[i][1]) < 1e-6 ? 0.0 : sides[i][1] > 0.0 ? -half : half;
        low.x += down * sides[i][0];
        low.y += down * sides[i][1];
        low.z += down * sides[i][2];
    }
    return low;
}

typedef struct Edge
{
    Loose loose;
    m3Pos3 low; // the place it stands on
    m3Pos3 at;
    m3Quat turn;
    bool held; // cannot turn
    double deepest;
} Edge;

// Every other one stands along the one border of a square of chunks, the
// rest along the other. Half of them lie along the border or square to it.
static void PickEdge(SearchRandom* random, Edge* edge, int32_t index, double top, bool blocks)
{
    edge->held = blocks || SearchChance(random, 0.7);
    // Two numbers in one call would come in the order the compiler likes.
    int32_t kind = 1 + SearchPick(random, 3);
    PickLoose(&edge->loose, kind, PickRadius(random, edge->held ? 10.0 : 4.0));
    double lean = SearchBetween(random, 0.02, 1.5);
    double roll = SearchBetween(random, 0.02, 1.5);
    int32_t on = SearchPick(random, 3); // an edge along z, one along x, or a corner
    m3Quat tilt = {0.0f, 0.0f, (float)sin(0.5 * lean), (float)cos(0.5 * lean)};
    m3Quat over = {(float)sin(0.5 * roll), 0.0f, 0.0f, (float)cos(0.5 * roll)};
    m3Quat turn = on == 0 ? tilt : on == 1 ? over : After(over, tilt);
    double yaw = SearchChance(random, 0.5) ? asin(1.0) * SearchPick(random, 2)
                                           : SearchBetween(random, 0.0, 3.0);
    edge->turn = After(turn, AboutUp(yaw));
    int32_t row = index / 2;
    double border = s_cell * 2 * CHUNK;
    border += SearchChance(random, 0.4) ? 0.0 : s_cell * SearchBetween(random, -0.5, 0.5);
    double along = 7.0 + 10.0 * row + SearchBetween(random, -1.0, 1.0);
    double room = edge->held ? 1.0 : 2.5 * edge->loose.radius / s_cell + 1.0;
    along = s_cell * fmin(fmax(along, room), s_cells.x - room);
    edge->low =
        (m3Pos3){index % 2 == 0 ? border : along, top - 0.002, index % 2 == 0 ? along : border};
    m3Pos3 low = LowestOf(&edge->loose, edge->turn);
    edge->at = (m3Pos3){edge->low.x - low.x, edge->low.y - low.y, edge->low.z - low.z};
    edge->deepest = 0.0;
}

// A capsule, crate or plank set down on an edge, a corner or an end over the
// border of two chunks does not sink into the floor. One that can turn falls
// over, and hits the floor harder. Over pits none can turn, as it would fall
// into them.
void SearchEdges(SearchTally* tally, uint64_t seed, int32_t scene)
{
    enum
    {
        COUNT = 12
    };
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 4100000u);
    int32_t layers = 3 + SearchPick(&random, 4);
    PickCell(&random);
    double top = s_cell * layers;
    FillGround(4, 1, 4, layers);
    bool blocks = scene % 3 != 0;
    if (blocks)
    {
        TakeBlocks(&random, layers);
    }
    const char* pattern = blocks ? "blocks" : Hollow(&random, scene / 3 % 4, layers);
    Edge edges[COUNT];
    for (int32_t i = 0; i < COUNT; ++i)
    {
        PickEdge(&random, &edges[i], i, top, blocks);
        CloseAround(edges[i].low.x, edges[i].low.z, layers);
    }
    m3World* world = GroundWorld(SearchChance(&random, 0.5));
    for (int32_t i = 0; i < COUNT; ++i)
    {
        AddLoose(world, &edges[i].loose, edges[i].at, edges[i].turn, 0.6f);
        bool held = edges[i].held;
        m3MotionLocks locks = {.angularX = held, .angularY = held, .angularZ = held};
        m3Body_SetMotionLocks(world, edges[i].loose.body, locks);
    }
    for (int32_t step = 0; step < 90; ++step)
    {
        SearchSteps(world, 1);
        for (int32_t i = 0; i < COUNT; ++i)
        {
            m3BodyId body = edges[i].loose.body;
            m3Pos3 low = LowestOf(&edges[i].loose, m3Body_GetRotation(world, body));
            m3Pos3 at = m3Body_GetPosition(world, body);
            double x = (at.x + low.x) / s_cell;
            double z = (at.z + low.z) / s_cell;
            // One that rolls off the ground's end is no concern of this group.
            if (x > 0.0 && x < s_cells.x && z > 0.0 && z < s_cells.z)
            {
                edges[i].deepest = SearchMost(edges[i].deepest, top - at.y - low.y);
            }
        }
    }
    for (int32_t i = 0; i < COUNT; ++i)
    {
        const Edge* e = &edges[i];
        double limit = e->held ? 0.015 : 0.06 + 0.05 * e->loose.radius;
        SearchCount(tally, e->deepest / limit, e->deepest > 3.0 * limit + 0.05,
                    "scene %d %s %d: %.0f mm deep; radius %.3f on %.3f %.3f over %s, %s, "
                    "cells of %.2f",
                    scene, s_kinds[e->loose.kind], i, 1e3 * e->deepest, e->loose.radius, e->low.x,
                    e->low.z, pattern, e->held ? "held" : "free", s_cell);
    }
    m3DestroyWorld(world);
}

// A body without friction that slides over such a floor keeps its speed and
// its height, for a second or up to the end of the ground.
void SearchSliding(SearchTally* tally, uint64_t seed, int32_t scene)
{
    enum
    {
        COUNT = 16
    };
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 2900000u);
    int32_t top = 3 + SearchPick(&random, 4);
    PickCell(&random);
    FillGround(6, 1, 4, top);
    const char* pattern = Hollow(&random, scene % 4, top);
    m3World* world = GroundWorld(scene / 4 % 2 != 0);
    Loose bodies[COUNT];
    double speeds[COUNT];
    int32_t steps[COUNT];
    double way[COUNT];
    double hop[COUNT] = {0};
    for (int32_t i = 0; i < COUNT; ++i)
    {
        Loose* b = &bodies[i];
        PickLoose(b, i % 5, PickRadius(&random, 10.0));
        speeds[i] = pow(2.0, SearchBetween(&random, 0.0, 5.0));
        double reach = 2.2 * b->radius + s_cell;
        double room = s_cell * s_cells.x - 2.0 * reach;
        steps[i] = (int32_t)fmin(60.0, 60.0 * room / speeds[i]);
        m3Pos3 at = {reach, s_cell * top + b->height,
                     SearchBetween(&random, reach, s_cell * s_cells.z - reach)};
        AddLoose(world, b, at, AboutUp(SearchBetween(&random, 0.0, 3.0)), 0.0f);
        m3Body_SetLinearVelocity(world, b->body, (m3Vec3){(float)speeds[i], 0.0f, 0.0f});
    }
    for (int32_t step = 0; step < 60; ++step)
    {
        SearchSteps(world, 1);
        for (int32_t i = 0; i < COUNT; ++i)
        {
            m3Pos3 at = m3Body_GetPosition(world, bodies[i].body);
            if (step < steps[i])
            {
                hop[i] = SearchMost(hop[i], fabs(at.y - bodies[i].start.y));
                way[i] = at.x - bodies[i].start.x;
            }
        }
    }
    for (int32_t i = 0; i < COUNT; ++i)
    {
        const Loose* b = &bodies[i];
        double whole = speeds[i] * steps[i] / 60.0;
        tally->highest = fmax(tally->highest, hop[i]);
        SearchCount(tally, SearchMost((whole - way[i]) / (0.05 * whole), hop[i] / 0.03), false,
                    "scene %d %s %d: went %.2f m of %.2f at %.1f m/s, %.0f mm off its height; "
                    "radius %.3f at %.3f over %s, cells of %.2f",
                    scene, s_kinds[b->kind], i, way[i], whole, speeds[i], 1e3 * hop[i], b->radius,
                    b->start.z, pattern, s_cell);
    }
    m3DestroyWorld(world);
}

typedef struct Pit
{
    int32_t x;
    int32_t z;
    int32_t wide;
    int32_t bottom;
} Pit;

static void Dig(Pit pit, int32_t top)
{
    for (int32_t i = 0; i < pit.wide * pit.wide; ++i)
    {
        for (int32_t y = pit.bottom; y < top; ++y)
        {
            *CellAt(pit.x + i % pit.wide, y, pit.z + i / pit.wide) = 0;
        }
    }
}

// Digs a pit of 1 to 3 cells over a bottom of 1 or 2. The third of five each
// way lies at a border of chunks, beside it or across it.
static Pit DigPit(SearchRandom* random, int32_t index, int32_t top)
{
    static const int32_t places[5] = {3, 9, 0, 22, 28};
    Pit pit;
    pit.wide = 1 + SearchPick(random, 3);
    int32_t besideX = CHUNK - SearchPick(random, pit.wide + 1);
    int32_t besideZ = CHUNK - SearchPick(random, pit.wide + 1);
    pit.x = index % 5 == 2 ? besideX : places[index % 5];
    pit.z = index / 5 == 2 ? besideZ : places[index / 5];
    pit.bottom = top > 3 && SearchChance(random, 0.3) ? 2 : 1;
    Dig(pit, top);
    return pit;
}

// One pit of 4 to 20 cells across the borders.
static Pit DigWidePit(SearchRandom* random, int32_t top)
{
    Pit pit;
    pit.wide = 4 + SearchPick(random, 17);
    pit.x = 6 + SearchPick(random, 21 - pit.wide);
    pit.z = 6 + SearchPick(random, 21 - pit.wide);
    pit.bottom = 1;
    Dig(pit, top);
    return pit;
}

// A body dropped into a pit it fits in comes to lie on the bottom.
void SearchPits(SearchTally* tally, uint64_t seed, int32_t scene)
{
    enum
    {
        COUNT = 25
    };
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 3300000u);
    int32_t top = 2 + SearchPick(&random, 9);
    PickCell(&random);
    FillGround(2, 1, 2, top);
    Pit pits[COUNT];
    bool wide = scene % 3 == 2;
    if (wide)
    {
        pits[0] = DigWidePit(&random, top);
    }
    for (int32_t i = 0; i < COUNT; ++i)
    {
        pits[i] = wide ? pits[0] : DigPit(&random, i, top);
    }
    m3World* world = GroundWorld(scene % 2 != 0);
    Loose bodies[COUNT];
    for (int32_t i = 0; i < COUNT; ++i)
    {
        int32_t kind = SearchPick(&random, 5);
        double half = 0.5 * s_cell * pits[i].wide;
        double reach = half * SearchBetween(&random, wide ? 0.05 : 0.2, 0.99);
        PickLoose(&bodies[i], kind, fmax(reach / WidthOf(kind), 0.01));
        double room = 0.9 * fmax(half - WidthOf(kind) * bodies[i].radius, 0.0);
        double x = s_cell * pits[i].x + half + room * SearchBetween(&random, -1.0, 1.0);
        m3Pos3 at = {x, s_cell * top + bodies[i].height + 0.3,
                     s_cell * pits[i].z + half + room * SearchBetween(&random, -1.0, 1.0)};
        AddLoose(world, &bodies[i], at, s_upright, 0.6f);
    }
    SearchSteps(world, 240);
    for (int32_t i = 0; i < COUNT; ++i)
    {
        const Loose* b = &bodies[i];
        double y = m3Body_GetPosition(world, b->body).y;
        double off = y - (s_cell * pits[i].bottom + b->height);
        SearchCount(
            tally, fabs(off) / 0.01, !(y >= 0.0),
            "scene %d %s %d: %.0f mm off the bottom; radius %.3f, pit %d cells wide at %d %d, "
            "bottom of %d, top at %d, cells of %.2f",
            scene, s_kinds[b->kind], i, 1e3 * off, b->radius, pits[i].wide, pits[i].x, pits[i].z,
            pits[i].bottom, top, s_cell);
    }
    m3DestroyWorld(world);
}

// A place in the ground along one axis, in cells: in the middle of a chunk,
// on the border of two, close to one, or anywhere the top is the nearest face.
static double PlaceIn(SearchRandom* random)
{
    double border = SearchChance(random, 0.5) ? 2 * CHUNK : 3 * CHUNK;
    switch (SearchPick(random, 4))
    {
    case 0:
        return SearchBetween(random, 2 * CHUNK + 2.4, 3 * CHUNK - 2.4);
    case 1:
        return border;
    case 2:
        return border + SearchBetween(random, -1.2, 1.2);
    default:
        return SearchBetween(random, 25.2, 54.8);
    }
}

static m3Quat AnyTurn(SearchRandom* random)
{
    double q[4];
    double square = 0.0;
    for (int32_t i = 0; i < 4; ++i)
    {
        q[i] = SearchBetween(random, -1.0, 1.0);
        square += q[i] * q[i];
    }
    double inverse = 1.0 / sqrt(square);
    return (m3Quat){(float)(q[0] * inverse), (float)(q[1] * inverse), (float)(q[2] * inverse),
                    (float)(q[3] * inverse)};
}

// A body set up to 22 cells deep into 48 cells of whole ground comes out on
// top, all of it.
void SearchBuried(SearchTally* tally, uint64_t seed, int32_t scene)
{
    enum
    {
        COUNT = 120
    };
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 3700000u);
    PickCell(&random);
    FillGround(5, 3, 5, 3 * CHUNK);
    double top = s_cell * s_cells.y;
    m3World* world = GroundWorld(scene % 2 != 0);
    static Loose bodies[COUNT];
    for (int32_t i = 0; i < COUNT; ++i)
    {
        PickLoose(&bodies[i], i % 5, PickRadius(&random, 10.0));
        double deep = s_cell * SearchBetween(&random, 0.0, 22.0);
        double x = s_cell * PlaceIn(&random);
        m3Pos3 at = {x, top - deep, s_cell * PlaceIn(&random)};
        m3Quat turn = SearchChance(&random, 0.5) ? AnyTurn(&random) : s_upright;
        AddLoose(world, &bodies[i], at, turn, 0.6f);
    }
    SearchSteps(world, 720);
    for (int32_t i = 0; i < COUNT; ++i)
    {
        const Loose* b = &bodies[i];
        m3Pos3 at = m3Body_GetPosition(world, b->body);
        double missing = top - at.y - LowestOf(b, m3Body_GetRotation(world, b->body)).y;
        SearchCount(tally, missing / 0.02, !(at.y >= 0.0),
                    "scene %d %s %d: %.2f m too deep; radius %.3f, set %.2f m deep at %.3f %.3f, "
                    "cells of %.2f",
                    scene, s_kinds[b->kind], i, missing, b->radius, top - b->start.y, b->start.x,
                    b->start.z, s_cell);
    }
    m3DestroyWorld(world);
}
