// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The group of ground_search for movers. A floor laid out of a hundred boxes
// is level, so a capsule that is sunk in it has one place to come out: on top,
// where it went in. Each box alone also has its sides for a way out, and those
// lead into the next box. The mover is a game's own: the planes around it, the
// move that they leave of the one it wants, and nothing else.

#include "ground_search.h"

#include <math.h>
#include <stddef.h>

enum
{
    MOVERS = 40,
    TICKS = 60,
    ROWS = 10
};

static const float s_skin = 0.02f;

typedef struct Floor
{
    double size;
    double high;
    double joint; // how far two boxes overlap, or the gap between them where it is negative
    bool oneBody; // the boxes are shapes of one body
    bool moves;   // and that could move: a platform
} Floor;

static m3World* LayFloor(const Floor* f)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = ROWS * ROWS;
    def.shapeCapacity = ROWS * ROWS;
    m3World* world = SearchWorld(&def);
    const m3Quat level = {0.0f, 0.0f, 0.0f, 1.0f};
    m3BodyId body = m3_nullBodyId;
    for (int32_t i = 0; i < ROWS * ROWS; ++i)
    {
        int32_t row = i / ROWS;
        m3Pos3 at = {f->size * (i % ROWS - 0.5 * (ROWS - 1)), -0.5 * f->high,
                     f->size * (row - 0.5 * (ROWS - 1))};
        m3ShapeDef shape = m3DefaultShapeDef();
        if (!f->oneBody)
        {
            body = SearchBody(world, m3_staticBody, at, level);
        }
        else
        {
            body = i == 0 ? SearchBody(world, f->moves ? m3_kinematicBody : m3_staticBody,
                                       (m3Pos3){0.0, 0.0, 0.0}, level)
                          : body;
            shape.localPosition = (m3Vec3){(float)at.x, (float)at.y, (float)at.z};
        }
        float half = (float)(0.5 * (f->size + f->joint));
        m3ShapeId id;
        SearchCheck(m3CreateBoxShape(world, body, &shape,
                                     (m3Vec3){half, (float)(0.5 * f->high), half}, &id));
    }
    return world;
}

// Sinks a capsule into the floor, by a hair to half its radius or in every third
// by more, so that its middle line is inside, and lets it stand, walk or run for
// a second. A harm is one that is not on top then, or was thrown. Each shape of a body that
// moves pushes for itself, but with a filter: so a mover that is deep in a platform of many
// boxes has one.
static void SinkMover(SearchTally* tally, SearchRandom* random, const m3World* world,
                      const Floor* f, int32_t scene)
{
    double radius = SearchBetween(random, 0.1, 0.5);
    double half = SearchChance(random, 0.1) ? 0.0 : SearchBetween(random, 0.1, 0.8);
    double low = 0.5 * radius;
    bool deep = SearchPick(random, 3) == 0;
    double sunk = deep ? radius + SearchBetween(random, 0.0, 0.4) * fmin(f->high, 2.0 * half + 0.1)
                       : pow(10.0, SearchBetween(random, -4.0, log10(low)));
    double speed = SearchChance(random, 0.3) ? 0.0 : SearchBetween(random, 0.5, 8.0);
    double way = SearchBetween(random, 0.0, 6.28);
    double room = 0.25 * ROWS * f->size;
    // No more than half its radius in a tick: this mover does not sweep.
    speed = fmin(speed, fmin(room, 30.0 * radius));
    m3Pos3 from = {SearchBetween(random, -room, room), half + radius - sunk,
                   SearchBetween(random, -room, room)};
    m3Pos3 at = from;
    double highest = 0.0;
    double tick = 1.0 / 60.0;
    for (int32_t i = 0; i < TICKS; ++i)
    {
        m3MoverPlane planes[M3_MAX_MOVER_PLANES];
        int32_t count =
            deep && f->moves
                ? m3World_CollideMoverFiltered(world, at, (float)half, (float)radius, s_skin,
                                               m3DefaultQueryFilter(), planes, M3_MAX_MOVER_PLANES)
                : m3World_CollideMover(world, at, (float)half, (float)radius, s_skin, planes,
                                       M3_MAX_MOVER_PLANES);
        m3Vec3 wish = {(float)(speed * tick * cos(way)), -0.05f, (float)(speed * tick * sin(way))};
        m3MoverMove move =
            m3SolveMover(wish, planes, count < M3_MAX_MOVER_PLANES ? count : M3_MAX_MOVER_PLANES);
        at.x += (double)move.translation.x;
        at.y += (double)move.translation.y;
        at.z += (double)move.translation.z;
        highest = SearchMost(highest, at.y - half - radius);
    }
    double under = half + radius - at.y;
    double aside = hypot(at.x - from.x - speed * cos(way), at.z - from.z - speed * sin(way));
    // Out of a seam the sides of two boxes may push by as much as a radius.
    // The edge of the next box within the skin lifts one that runs, by less than the skin.
    double off = SearchMost(under / 0.01, highest / (1.05 * (double)s_skin));
    double score = SearchMost(off, aside / (2.0 * radius + 0.1));
    SearchCount(
        tally, score, !(score <= 1.0),
        "scene %d: under %.0f mm, over %.0f, aside %.0f; radius %.2f half %.2f sunk %.4f at "
        "%.2f %.2f, %.1f m/s; boxes of %.1f x %.1f, joint %.3f%s",
        scene, 1e3 * under, 1e3 * highest, 1e3 * aside, radius, half, sunk, from.x, from.z, speed,
        f->size, f->high, f->joint,
        f->moves     ? ", a platform"
        : f->oneBody ? ", one body"
                     : "");
    tally->highest = fmax(tally->highest, highest);
}

// A level as it is made: floors with rugs and tiles on them, walls with panels, stairs,
// shelves, fences and corners, all of them upright boxes turned about the vertical. What a
// mover overlaps is measured from these and not asked of the engine.
typedef struct Piece
{
    double at[3];
    double half[3];
    double yaw;
} Piece;

enum
{
    PIECES = 64
};

typedef struct Level
{
    Piece pieces[PIECES];
    int32_t count;
    const char* name;
} Level;

// A mover that is sunk in a level: where it stands, and against which way it went in.
typedef struct Sunk
{
    double at[3];
    double out[3];
    double radius;
    double half;
    double depth;
    double reach;  // how far aside it may come out
    double inward; // how far on it may get, where there is room past what it is in
} Sunk;

static void Put(Level* level, double x, double y, double z, double hx, double hy, double hz,
                double yaw)
{
    if (level->count < PIECES)
    {
        level->pieces[level->count] = (Piece){{x, y, z}, {hx, hy, hz}, yaw};
        level->count += 1;
    }
}

// How deep an upright capsule is in a piece, by the distance of its middle line to the box.
static double DepthIn(const Piece* piece, const double at[3], double radius, double half)
{
    double x = at[0] - piece->at[0];
    double z = at[2] - piece->at[2];
    double side[3] = {fabs(cos(piece->yaw) * x - sin(piece->yaw) * z) - piece->half[0],
                      fabs(at[1] - piece->at[1]) - piece->half[1] - half,
                      fabs(sin(piece->yaw) * x + cos(piece->yaw) * z) - piece->half[2]};
    double out = hypot(hypot(fmax(side[0], 0.0), fmax(side[1], 0.0)), fmax(side[2], 0.0));
    double in = fmin(fmax(fmax(side[0], side[1]), side[2]), 0.0);
    return radius - out - in;
}

static double DepthInLevel(const Level* level, const double at[3], double radius, double half)
{
    double deepest = 0.0;
    for (int32_t i = 0; i < level->count; ++i)
    {
        deepest = fmax(deepest, DepthIn(&level->pieces[i], at, radius, half));
    }
    return deepest;
}

// A floor of 20 by 20 m, or a small one whose edge is near, with a rug or tiles on it.
static void LayRugs(Level* level, SearchRandom* random, Sunk* mover)
{
    bool tiles = SearchChance(random, 0.5);
    double wide = SearchChance(random, 0.5) ? 10.0 : SearchBetween(random, 1.0, 2.5);
    double thick = SearchBetween(random, 0.01, 0.05);
    level->name = tiles ? "tiles" : "a rug";
    Put(level, 0.0, -0.5, 0.0, wide, 0.5, wide, 0.0);
    double size = tiles ? SearchBetween(random, 0.3, 0.6) : SearchBetween(random, 0.4, 2.0);
    for (int32_t i = 0; i < (tiles ? 49 : 1); ++i)
    {
        double x = tiles ? (i % 7 - 3) * size : 0.0;
        double z = tiles ? ((double)(i - i % 7) / 7.0 - 3.0) * size : 0.0;
        double h = 0.5 * size - (tiles ? 0.001 : 0.0);
        Put(level, x, 0.5 * thick, z, h, 0.5 * thick, h, 0.0);
    }
    mover->at[0] = SearchBetween(random, -0.5, 0.5) * fmin(size, 1.0);
    mover->at[1] = mover->half + mover->radius + thick - mover->depth;
    mover->at[2] = SearchBetween(random, -0.5, 0.5) * fmin(size, 1.0);
    mover->out[1] = 1.0;
}

// A wall with a panel before it, or a corner of two walls, or a fence of slats, on a floor.
// The mover goes in from the front, and not past the middle of what it goes into.
static void RaiseWalls(Level* level, SearchRandom* random, int32_t kind, Sunk* mover)
{
    static const char* const names[] = {"a panel on a wall", "a fence", "a corner", "a shelf"};
    double thick = kind == 1 ? SearchBetween(random, 0.02, 0.06) : SearchBetween(random, 0.1, 0.4);
    double front = 0.0;
    level->name = names[kind];
    Put(level, 0.0, -0.5, 0.0, 10.0, 0.5, 10.0, 0.0);
    if (kind == 1)
    {
        double wide = SearchBetween(random, 0.05, 0.15);
        double gap = SearchBetween(random, 0.03, 0.15);
        for (int32_t i = 0; i < 40; ++i)
        {
            Put(level, (i - 20) * (wide + gap), 0.6, -0.5 * thick, 0.5 * wide, 0.6, 0.5 * thick,
                0.0);
        }
    }
    else
    {
        Put(level, 0.0, 1.5, -0.5 * thick, 5.0, 1.5, 0.5 * thick, 0.0);
    }
    if (kind == 0)
    {
        front = SearchBetween(random, 0.01, 0.05);
        Put(level, 0.0, 1.0, 0.5 * front, SearchBetween(random, 0.2, 1.0),
            SearchBetween(random, 0.3, 0.9), 0.5 * front, 0.0);
    }
    if (kind == 2)
    {
        Put(level, -5.0, 1.5, 0.0, 5.0, 1.5, 5.0, 0.0);
    }
    if (kind == 3)
    {
        Put(level, 0.0, SearchBetween(random, 0.3, 1.5), 0.15, 2.0, 0.02, 0.15, 0.0);
        front = 0.3;
    }
    // Past the middle of a wall its other side is nearer.
    mover->depth = fmin(mover->depth, mover->radius + 0.4 * (kind == 3 ? 0.1 : thick + front));
    mover->inward += front; // beside a panel, or under the shelf
    mover->at[0] = kind == 2 ? mover->radius - SearchBetween(random, 0.0, 0.5) * mover->radius
                             : SearchBetween(random, -0.3, 0.3);
    mover->at[1] = mover->half + mover->radius;
    mover->at[2] = front + mover->radius - mover->depth;
    mover->out[2] = 1.0;
    mover->reach += kind == 2 ? mover->radius : 0.0;
}

// Stairs of solid steps or of treads in the air, and the mover in one of them from above.
static void BuildStairs(Level* level, SearchRandom* random, Sunk* mover)
{
    double rise = SearchBetween(random, 0.12, 0.25);
    double run = SearchBetween(random, 0.25, 0.4);
    bool solid = SearchChance(random, 0.5);
    level->name = solid ? "stairs" : "treads";
    Put(level, 0.0, -0.5, 0.0, 10.0, 0.5, 10.0, 0.0);
    for (int32_t i = 0; i < 12; ++i)
    {
        double top = rise * (i + 1);
        double half = solid ? 0.5 * top : 0.03;
        Put(level, 0.0, top - half, run * i, 1.0, half, 0.5 * run, 0.0);
    }
    int32_t step = 3 + SearchPick(random, 6);
    mover->depth = fmin(mover->depth, mover->radius + (solid ? 0.1 : 0.02));
    mover->at[1] = rise * (step + 1) + mover->half + mover->radius - mover->depth;
    mover->at[2] = run * step + SearchBetween(random, -0.3, 0.3) * run;
    mover->out[1] = 1.0;
    // The steps above may push it down the stairs.
    mover->reach += 2.0 * mover->radius;
    mover->inward = rise * (step + 1);
}

// Two walls that meet at 2 to 30 degrees, and the mover between them, in both alike.
static void RaiseWedge(Level* level, SearchRandom* random, Sunk* mover)
{
    double angle = SearchBetween(random, 2.0, 30.0) * 3.14159265358979 / 180.0;
    double turn = 0.5 * angle;
    level->name = "a wedge";
    Put(level, 0.0, -0.5, 0.0, 60.0, 0.5, 60.0, 0.0);
    Put(level, 0.0, 10.0, -5.0, 5.0, 10.0, 5.0, 0.0);
    for (int32_t side = -1; side <= 1; side += 2)
    {
        // The face of each goes through the corner at the origin and opens along z.
        double x = 20.0 * sin(turn) + 1.0 * cos(turn);
        double z = 20.0 * cos(turn) - 1.0 * sin(turn);
        Put(level, side * x, 10.0, z, 1.0, 10.0, 20.0, side * turn);
    }
    mover->depth = fmin(mover->depth, mover->radius + 0.3);
    mover->at[1] = mover->half + mover->radius;
    mover->at[2] = (mover->radius - fmin(mover->depth, 0.9 * mover->radius)) / sin(turn);
    mover->out[2] = 1.0;
    mover->reach += mover->radius / sin(turn);
}

static void SinkInLevel(SearchTally* tally, SearchRandom* random, int32_t scene)
{
    Level level = {0};
    Sunk mover = {0};
    mover.radius = SearchBetween(random, 0.15, 0.5);
    mover.half = SearchChance(random, 0.1) ? 0.0 : SearchBetween(random, 0.2, 0.7);
    mover.depth = SearchChance(random, 0.3)
                      ? mover.radius + SearchBetween(random, 0.0, 0.3)
                      : mover.radius * pow(10.0, SearchBetween(random, -3.0, 0.0));
    mover.reach = 2.0 * mover.radius + 0.1;
    mover.inward = 0.03;
    int32_t kind = SearchPick(random, 7);
    if (kind == 0)
    {
        LayRugs(&level, random, &mover);
    }
    else if (kind <= 4)
    {
        RaiseWalls(&level, random, kind - 1, &mover);
    }
    else if (kind == 5)
    {
        BuildStairs(&level, random, &mover);
    }
    else
    {
        RaiseWedge(&level, random, &mover);
    }
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = SearchWorld(&def);
    for (int32_t i = 0; i < level.count; ++i)
    {
        const Piece* p = &level.pieces[i];
        m3Quat turn = {0.0f, (float)sin(0.5 * p->yaw), 0.0f, (float)cos(0.5 * p->yaw)};
        m3BodyId body =
            SearchBody(world, m3_staticBody, (m3Pos3){p->at[0], p->at[1], p->at[2]}, turn);
        m3ShapeDef shape = m3DefaultShapeDef();
        m3ShapeId id;
        SearchCheck(m3CreateBoxShape(
            world, body, &shape, (m3Vec3){(float)p->half[0], (float)p->half[1], (float)p->half[2]},
            &id));
    }
    SearchSteps(world, 1);
    // It pushes on into what it is in, or stands.
    double push =
        SearchChance(random, 0.5) ? 0.0 : SearchBetween(random, 0.0, 0.5 * (double)s_skin);
    m3Vec3 wish = {(float)(-push * mover.out[0]), -0.5f * s_skin, (float)(-push * mover.out[2])};
    m3Pos3 at = {mover.at[0], mover.at[1], mover.at[2]};
    double before = DepthInLevel(&level, mover.at, mover.radius, mover.half);
    double deepest = 0.0;
    double depth = before;
    double inward = 0.0;
    for (int32_t i = 0; i < TICKS; ++i)
    {
        m3MoverPlane planes[M3_MAX_MOVER_PLANES];
        int32_t count = m3World_CollideMover(world, at, (float)mover.half, (float)mover.radius,
                                             s_skin, planes, M3_MAX_MOVER_PLANES);
        m3MoverMove move =
            m3SolveMover(wish, planes, count < M3_MAX_MOVER_PLANES ? count : M3_MAX_MOVER_PLANES);
        at.x += (double)move.translation.x;
        at.y += (double)move.translation.y;
        at.z += (double)move.translation.z;
        const double now[3] = {at.x, at.y, at.z};
        depth = DepthInLevel(&level, now, mover.radius, mover.half);
        deepest = SearchMost(deepest, depth - before);
        inward = SearchMost(inward, -(at.x - mover.at[0]) * mover.out[0] -
                                        (at.y - mover.at[1]) * mover.out[1] -
                                        (at.z - mover.at[2]) * mover.out[2]);
    }
    double aside = hypot(at.x - mover.at[0], at.z - mover.at[2]);
    double score = SearchMost(SearchMost(depth, deepest) / 0.01, inward / mover.inward);
    score = SearchMost(score, aside / mover.reach);
    SearchCount(tally, score, !(score <= 1.0),
                "scene %d: %s: in by %.0f mm, deeper by %.0f, inward %.0f, aside %.0f of %.0f; "
                "radius %.2f half %.2f sunk %.4f at %.2f %.2f %.2f, push %.3f",
                scene, level.name, 1e3 * depth, 1e3 * deepest, 1e3 * inward, 1e3 * aside,
                1e3 * mover.reach, mover.radius, mover.half, mover.depth, mover.at[0], mover.at[1],
                mover.at[2], push);
    m3DestroyWorld(world);
}

// What presses on a mover from two sides, or is just as high as it: a ceiling that comes down,
// a lift that rises to one, a door that closes on a wall, and a passage. It stays between the
// two, however they press, and can still walk along them.
static void Squeeze(SearchTally* tally, SearchRandom* random, int32_t scene)
{
    static const char* const names[4] = {"a ceiling comes down", "a lift rises", "a door closes",
                                         "a passage"};
    int32_t kind = SearchPick(random, 4);
    double radius = SearchBetween(random, 0.15, 0.5);
    double half = SearchChance(random, 0.1) ? 0.0 : SearchBetween(random, 0.2, 0.7);
    double thick = SearchBetween(random, 0.05, 0.4);
    double reach = kind == 2 ? radius : half + radius; // of the mover, to what presses
    double press =
        kind == 3 ? SearchBetween(random, -0.005, 0.003) : SearchBetween(random, 0.002, 0.03);
    double speed = SearchBetween(random, 0.1, 3.0) / 60.0;
    double apart = kind == 3 ? -press : 0.1;
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = SearchWorld(&def);
    const m3Quat level = {0.0f, 0.0f, 0.0f, 1.0f};
    m3ShapeDef shape = m3DefaultShapeDef();
    m3ShapeId id;
    // The two sides, along x for a door and else along y; the second may be what moves.
    m3BodyId sides[2];
    double place[2] = {-reach - 0.5 * thick, reach + apart + 0.5 * thick};
    int32_t moves = kind == 1 ? 0 : 1;
    double toward = moves == 0 ? 1.0 : -1.0;
    for (int32_t i = 0; i < 2; ++i)
    {
        m3BodyType type = kind != 3 && i == moves ? m3_kinematicBody : m3_staticBody;
        m3Pos3 at = {kind == 2 ? place[i] : 0.0, kind == 2 ? 0.0 : place[i], 0.0};
        sides[i] = SearchBody(world, type, at, level);
        float d = (float)(0.5 * thick);
        SearchCheck(m3CreateBoxShape(world, sides[i], &shape,
                                     kind == 2 ? (m3Vec3){d, 3.0f, 3.0f} : (m3Vec3){3.0f, d, 3.0f},
                                     &id));
    }
    if (kind == 2)
    {
        m3BodyId floor =
            SearchBody(world, m3_staticBody, (m3Pos3){0.0, -half - radius - 0.5, 0.0}, level);
        SearchCheck(m3CreateBoxShape(world, floor, &shape, (m3Vec3){10.0f, 0.5f, 10.0f}, &id));
    }
    SearchSteps(world, 1);
    double walk = SearchChance(random, 0.3) ? 0.0 : SearchBetween(random, 0.005, 0.02);
    m3Pos3 at = {0.0, 0.0, 0.0};
    double past = 0.0; // how far the mover's middle is beyond where the two leave it
    double gone = 0.0;
    for (int32_t i = 0; i < TICKS; ++i)
    {
        double still = place[1] - place[0] - thick - 2.0 * reach + press; // to go
        if (kind != 3 && still > 0.0)
        {
            place[moves] += toward * fmin(speed, still);
            m3Body_SetTransform(
                world, sides[moves],
                (m3Pos3){kind == 2 ? place[moves] : 0.0, kind == 2 ? 0.0 : place[moves], 0.0},
                level);
        }
        m3MoverPlane planes[M3_MAX_MOVER_PLANES];
        int32_t count = m3World_CollideMover(world, at, (float)half, (float)radius, s_skin, planes,
                                             M3_MAX_MOVER_PLANES);
        m3Vec3 wish = {0.0f, -0.5f * s_skin, (float)walk};
        m3MoverMove move =
            m3SolveMover(wish, planes, count < M3_MAX_MOVER_PLANES ? count : M3_MAX_MOVER_PLANES);
        at.x += (double)move.translation.x;
        at.y += (double)move.translation.y;
        at.z += (double)move.translation.z;
        double on = kind == 2 ? at.x : at.y;
        double low = place[0] + 0.5 * thick + reach - on;
        double high = on - place[1] + 0.5 * thick + reach;
        past = SearchMost(past, SearchMost(low, high));
        gone = SearchMost(gone, hypot(kind == 2 ? at.y : at.x, at.z - walk * (i + 1)));
    }
    double lag = 0.5 * walk * TICKS - at.z;
    double score = SearchMost(past / (fabs(press) + speed + 0.02), lag > 1.0e-4 ? 2.0 : 0.0);
    score = SearchMost(score, (gone - 0.5 * walk * TICKS) / 0.1);
    SearchCount(tally, score, !(score <= 1.0),
                "scene %d: %s: past by %.1f mm, aside %.0f, went %.0f of %.0f; radius %.2f half "
                "%.2f, pressed by %.1f, %.2f m/s, %.2f thick",
                scene, names[kind], 1e3 * past, 1e3 * gone, 1e3 * at.z, 1e3 * walk * TICKS, radius,
                half, 1e3 * press, 60.0 * speed, thick);
    m3DestroyWorld(world);
}

void SearchMovers(SearchTally* tally, uint64_t seed, int32_t scene)
{
    static const double sizes[4] = {0.5, 1.0, 2.0, 4.0};
    static const double joints[3] = {0.0, 0.05, -0.002};
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 6100000u);
    Floor f;
    f.size = sizes[SearchPick(&random, 4)];
    f.high = SearchBetween(&random, 0.2, 2.0);
    f.joint = joints[SearchPick(&random, 3)];
    f.oneBody = SearchChance(&random, 0.5);
    f.moves = f.oneBody && scene % 2 == 0;
    m3World* world = LayFloor(&f);
    SearchSteps(world, 1);
    for (int32_t i = 0; i < MOVERS; ++i)
    {
        SinkMover(tally, &random, world, &f, scene);
    }
    m3DestroyWorld(world);
    for (int32_t i = 0; i < MOVERS; ++i)
    {
        SinkInLevel(tally, &random, scene);
        Squeeze(tally, &random, scene);
    }
}
