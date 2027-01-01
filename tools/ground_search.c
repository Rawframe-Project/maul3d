// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// ground_search: puts tens of thousands of random bodies on ground of many
// makes and asks of each whether it lies where it has to and goes as it
// should. A test of one scene cannot see a rule that is wrong for one pose
// in a thousand; this can. CI compares each group with what it found on main,
// which tools/ground-search.txt holds.
//
// What each group varies, on ground that stands still and, but for rough, does
// not slope and is not turned:
//
//   crossing steps landing resting lines   four tiles of 8 m that meet in a point:
//       boxes, meshes, height fields and mixtures. Balls and capsules of 5 to
//       63 cm, lying, upright or leaning, 0.5 to 10 m/s. All level for
//       crossing, up to 6 mm apart for steps, either for the others. For
//       landing they come down at up to 12 m/s from up to 3 cm. What a true
//       step does to a body is right or wrong by itself: all but crossing ask
//       whether the body does the same on the same steps without a seam, where
//       the lower tile goes on below the higher one.
//   belts     a still tile beside one that runs at 1 m/s, up to 4.5 mm higher,
//             and bodies that reach over its edge and do not touch it.
//   balls     60 m of tiles of 1 m; balls of 3 to 20 cm at 30 to 50 m/s,
//             rolled or thrown flat.
//   borders   two tiles, one 2.4 mm lower; capsules held over the border.
//   cavities edges sliding   floors of voxels, 3 to 6 layers, whole on top,
//       over random empty cells, tunnels, a room, or of another depth in
//       each chunk; for edges also over blocks taken out, with narrow pits
//       beside the borders. Cells of 10, 25 and 100 cm, bodies with a radius
//       of a fifth of a cell to ten cells, at borders and corners of chunks:
//       balls, capsules, crates, planks and cylinders set down flat; crates,
//       planks and capsules on an edge, a corner or an end, free or held;
//       and all five sliding at 1 to 32 m/s.
//   pits      the same bodies in pits of 1 to 3 and of 4 to 20 cells.
//   buried    the same up to 22 cells deep in whole ground.
//   deep      balls and capsules of 4 mm to 1.4 m on rough meshes, height fields
//             and voxels with cells of 1 to 30 cm, up to 18 mm above them. They
//             are so slow that all they can meet in a step is within a
//             contact's reach as it begins. A fault is a step that brings one
//             more than 2 mm deeper than it was, a harm more than 10. The depth
//             is computed from the ground's own triangles and columns.
//   long      the same of long and flat bodies: capsules, boards, six-sided rods
//             and bodies of two or three of them, level or leaning, half of
//             them spinning.
//   rough     balls, capsules and boxes at up to 20 m/s on meshes, height
//             fields and voxels of ridges or random heights, half of them
//             turned; the bodies meet each other too. Whether they go as they
//             should is not known there. A fault is a world whose snapshot,
//             taken after every step, another world refuses, writes back with
//             other bytes or steps on from to another hash.
//   movers    capsules that a game moves itself by the planes around them, sunk
//             by a hair to past their radius in a level floor of 100 boxes of
//             0.5 to 4 m, which meet, overlap or leave a gap. They stand or go at
//             up to 8 m/s and have to be on top a second later. As many again are
//             in levels of rugs, tiles, panels, fences, corners, shelves and
//             stairs, and between a lift, a ceiling or a door and what it goes to.
//
// What none of them asks yet: whether a body comes to rest on one tile without
// a seam (resting and lines ask only those that do), what a true step takes
// and how high it throws, crates and hulls on tiles, slopes, turned or moving
// ground, filters between a body and one of the shapes below it, sensors,
// bodies on bodies, joints, soft bodies, the built-in character and wheels. A fault that a
// reader finds and no group does belongs in a group first.
//
//   ground_search list                 the groups
//   ground_search <group> [seed]       one group, with its ten worst bodies
//   ground_search <group> <seed> restore
//                                      the same, with every step snapshot and
//                                      restored into a second world, which
//                                      must go on to the same bits
//   ground_search <group> check <file> [seed]
//                                      the same, and exits 1 when the group
//                                      is worse than the file allows
//   ground_search <group> measure      the group's line for the file, from
//                                      thirty seeds

#include "ground_search.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

SearchRandom SearchSeed(uint64_t seed, uint64_t scene)
{
    SearchRandom random = {seed * 1000003u + scene * 7919u + 11u};
    (void)SearchBetween(&random, 0.0, 1.0);
    (void)SearchBetween(&random, 0.0, 1.0);
    return random;
}

double SearchBetween(SearchRandom* random, double low, double high)
{
    random->state = random->state * 6364136223846793005u + 1442695040888963407u;
    return low + (high - low) * ((double)(random->state >> 40) / 16777216.0);
}

int32_t SearchPick(SearchRandom* random, int32_t count)
{
    return (int32_t)SearchBetween(random, 0.0, (double)count);
}

bool SearchChance(SearchRandom* random, double share)
{
    return SearchBetween(random, 0.0, 1.0) < share;
}

double SearchMost(double a, double b)
{
    return a > b || isnan(a) ? a : b;
}

void SearchCount(SearchTally* tally, double score, bool harm, const char* format, ...)
{
    score = isfinite(score) ? score : 1.0e5;
    tally->bodies += 1;
    tally->harms += harm ? 1 : 0;
    if (!harm && !(score > 1.0))
    {
        return;
    }
    tally->faults += 1;
    // Harms are listed before all others.
    double rank = harm ? 1.0e6 + score : score;
    int32_t at = SEARCH_WORST;
    while (at > 0 && rank > tally->worst[at - 1].score)
    {
        at -= 1;
        if (at + 1 < SEARCH_WORST)
        {
            tally->worst[at + 1] = tally->worst[at];
        }
    }
    if (at < SEARCH_WORST)
    {
        tally->worst[at].score = rank;
        va_list arguments;
        va_start(arguments, format);
        (void)vsnprintf(tally->worst[at].what, sizeof(tally->worst[at].what), format, arguments);
        va_end(arguments);
    }
}

void SearchCheck(m3Result result)
{
    if (result != m3_success)
    {
        printf("the library refused a call: status %d\n", (int)result);
        exit(2);
    }
}

// With `restore`, every step goes through a snapshot (SearchRestored).
static bool s_restores;
static m3WorldDef s_def;
static int64_t s_restored;

m3World* SearchWorld(const m3WorldDef* def)
{
    s_def = *def;
    m3World* world;
    SearchCheck(m3CreateWorld(def, &world));
    return world;
}

m3BodyId SearchBody(m3World* world, m3BodyType type, m3Pos3 at, m3Quat turn)
{
    m3BodyDef def = m3DefaultBodyDef();
    def.type = type;
    def.position = at;
    def.rotation = turn;
    m3BodyId body;
    SearchCheck(m3CreateBody(world, &def, &body));
    return body;
}

void SearchSteps(m3World* world, int32_t count)
{
    if (s_restores)
    {
        int32_t steps;
        const char* lost = SearchRestored(world, &s_def, count, &steps);
        if (lost != NULL)
        {
            printf("the snapshot of a step %s\n", lost);
            exit(3);
        }
        s_restored += steps;
        return;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        SearchCheck(m3World_Step(world, 1.0f / 60.0f, 4));
    }
}

m3ShapeDef SearchLoose(void)
{
    m3ShapeDef def = m3DefaultShapeDef();
    def.categoryBits = 2;
    def.maskBits = 1;
    return def;
}

// Floors of tiles: boxes, meshes and height fields side by side.

typedef enum TileKind
{
    TILE_BOX,
    TILE_MESH,
    TILE_FIELD,
    TILE_KINDS,
} TileKind;

static const m3Quat s_upright = {0.0f, 0.0f, 0.0f, 1.0f};

typedef struct Tile
{
    TileKind kind;
    double x; // its middle
    double y; // its top
    double z;
    double halfX;
    double halfZ;
    double belt; // the speed of its surface along z
} Tile;

// A mesh or a field has square cells of a quarter of its shorter side.
static m3ShapeId AddTile(m3World* world, m3BodyId body, const Tile* tile)
{
    enum
    {
        MOST = 60
    };
    m3ShapeId id;
    m3ShapeDef def = m3DefaultShapeDef();
    def.surfaceVelocity = (m3Vec3){0.0f, 0.0f, (float)tile->belt};
    if (tile->kind == TILE_BOX)
    {
        def.localPosition = (m3Vec3){(float)tile->x, (float)(tile->y - 0.5), (float)tile->z};
        m3Vec3 half = {(float)tile->halfX, 0.5f, (float)tile->halfZ};
        SearchCheck(m3CreateBoxShape(world, body, &def, half, &id));
        return id;
    }
    def.localPosition =
        (m3Vec3){(float)(tile->x - tile->halfX), (float)tile->y, (float)(tile->z - tile->halfZ)};
    double cell = 0.5 * fmin(tile->halfX, tile->halfZ);
    int32_t countX = (int32_t)(2.0 * tile->halfX / cell + 0.5) + 1;
    int32_t countZ = (int32_t)(2.0 * tile->halfZ / cell + 0.5) + 1;
    int32_t count = countX * countZ;
    if (count > 5 * MOST)
    {
        printf("a tile of %d corners is too large\n", (int)count);
        exit(2);
    }
    if (tile->kind == TILE_FIELD)
    {
        static const float flat[5 * MOST];
        SearchCheck(
            m3CreateHeightFieldShape(world, body, &def, flat, countX, countZ, (float)cell, &id));
        return id;
    }
    m3Vec3 vertices[5 * MOST];
    uint16_t indices[6 * 5 * MOST];
    int32_t used = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t row = i / countZ;
        int32_t column = i % countZ;
        vertices[i] = (m3Vec3){(float)(row * cell), 0.0f, (float)(column * cell)};
        if (row < countX - 1 && column < countZ - 1)
        {
            const int32_t corner[6] = {i, i + 1, i + countZ, i + countZ, i + 1, i + countZ + 1};
            for (int32_t k = 0; k < 6; ++k)
            {
                indices[used++] = (uint16_t)corner[k];
            }
        }
    }
    SearchCheck(m3CreateMeshShape(world, body, &def, vertices, count, indices, used / 3, &id));
    return id;
}

// A ball or a capsule beside or over the point where four tiles meet, whose
// tops differ by up to 6 mm.
#define PATCHES     60
#define PATCH_APART 20.0

typedef struct Patch
{
    m3Pos3 middle; // where the four tiles meet
    double tops[4];
    double top; // the highest and the lowest tile
    double low;
    double radius;
    double length; // from a capsule's middle to its end, 0 for a ball
    double lean;   // of a capsule, from lying to upright
    double turn;
    double x; // from the middle of the patch
    double z;
    double speedX;
    double speedZ;
    double fall;  // how fast it comes down
    double above; // how high over the highest tile it begins
    m3BodyId body;
    m3Pos3 start;
} Patch;

static const char* TileNames(const TileKind kinds[4])
{
    static char names[5];
    for (int32_t i = 0; i < 4; ++i)
    {
        names[i] = "bmf"[kinds[i]];
    }
    return names;
}

static m3Vec3 PatchEnd(const Patch* patch)
{
    return (m3Vec3){(float)(patch->length * cos(patch->lean) * cos(patch->turn)),
                    (float)(patch->length * sin(patch->lean)),
                    (float)(patch->length * cos(patch->lean) * sin(patch->turn))};
}

static void AddRound(m3World* world, m3BodyId body, const m3ShapeDef* def, double radius,
                     m3Vec3 end)
{
    m3ShapeId id;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, (float)radius};
    m3Capsule capsule = {{-end.x, -end.y, -end.z}, end, (float)radius};
    bool round = end.x == 0.0f && end.y == 0.0f && end.z == 0.0f;
    SearchCheck(round ? m3CreateSphereShape(world, body, def, &ball, &id)
                      : m3CreateCapsuleShape(world, body, def, &capsule, &id));
}

static m3Pos3 PatchMiddle(int32_t index)
{
    int32_t row = index / 8;
    return (m3Pos3){PATCH_APART * (index % 8), 0.0, PATCH_APART * row};
}

static void PickTiles(SearchRandom* random, double levels, Patch* patch, TileKind kinds[4])
{
    bool level = SearchChance(random, levels);
    int32_t mix = SearchPick(random, 4);
    patch->top = 0.0;
    patch->low = 1.0;
    for (int32_t i = 0; i < 4; ++i)
    {
        kinds[i] = (TileKind)(mix < 3 ? mix : SearchPick(random, TILE_KINDS));
        patch->tops[i] = level ? 0.0 : SearchBetween(random, 0.0, 0.006);
        patch->top = fmax(patch->top, patch->tops[i]);
        patch->low = fmin(patch->low, patch->tops[i]);
    }
}

// Four tiles of 8 m that meet in a point. Seamless, level ones are one tile,
// and others go on below the higher ones beside them, so that no edge is there
// but those of the steps.
static void LayTiles(m3World* world, const Patch* patch, const TileKind kinds[4], bool seamless)
{
    m3BodyId ground = SearchBody(world, m3_staticBody, patch->middle, s_upright);
    if (seamless && patch->top == patch->low)
    {
        Tile whole = {kinds[0], 0.0, patch->top, 0.0, 8.0, 8.0, 0.0};
        (void)AddTile(world, ground, &whole);
        return;
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        double x = (i & 1) != 0 ? 4.0 : -4.0;
        double z = (i & 2) != 0 ? 4.0 : -4.0;
        bool belowX = seamless && patch->tops[i ^ 1] > patch->tops[i];
        bool belowZ = seamless && patch->tops[i ^ 2] > patch->tops[i];
        Tile alone = {kinds[i], x, patch->tops[i], z, 4.0, 4.0, 0.0};
        Tile longX = {kinds[i], 0.0, patch->tops[i], z, 8.0, 4.0, 0.0};
        Tile longZ = {kinds[i], x, patch->tops[i], 0.0, 4.0, 8.0, 0.0};
        if (belowX)
        {
            (void)AddTile(world, ground, &longX);
        }
        if (belowZ)
        {
            (void)AddTile(world, ground, &longZ);
        }
        if (!belowX && !belowZ)
        {
            (void)AddTile(world, ground, &alone);
        }
    }
}

// The tiles are all level for a share of the patches.
static void AddPatchGround(m3World* world, SearchRandom* random, int32_t index, double levels,
                           Patch* patch, TileKind kinds[4])
{
    patch->middle = PatchMiddle(index);
    PickTiles(random, levels, patch, kinds);
    LayTiles(world, patch, kinds, false);
}

static void PickRound(SearchRandom* random, Patch* patch)
{
    patch->radius = pow(10.0, SearchBetween(random, -1.3, -0.2));
    patch->length =
        SearchChance(random, 0.3) ? 0.0 : patch->radius * SearchBetween(random, 0.2, 3.0);
    patch->turn = SearchBetween(random, 0.0, 6.2832);
    int32_t pose = SearchPick(random, 4);
    patch->lean = pose < 2 ? 0.0 : pose == 2 ? 1.5708 : SearchBetween(random, 0.0, 1.5708);
    patch->above = 0.001;
    double reach = patch->radius + patch->length;
    patch->x = SearchBetween(random, -1.0, 1.0) * reach;
    patch->z = SearchChance(random, 0.5) ? SearchBetween(random, -1.0, 1.0) * reach
                                         : SearchBetween(random, 1.0, 2.0);
}

// Moves a lying capsule so that its middle or an end is within 3 mm of the
// line between two tiles, or of the point where four meet.
static void OntoLine(SearchRandom* random, Patch* patch)
{
    patch->lean = 0.0;
    patch->length = patch->length == 0.0 ? patch->radius : patch->length;
    int32_t alongX = SearchPick(random, 3) - 1;
    int32_t alongZ = SearchPick(random, 3) - 1;
    patch->x = alongX * patch->length * cos(patch->turn) + SearchBetween(random, -0.003, 0.003);
    if (SearchChance(random, 0.5))
    {
        patch->z = alongZ * patch->length * sin(patch->turn) + SearchBetween(random, -0.003, 0.003);
    }
}

static void SetOnPatch(m3World* world, Patch* patch, bool sliding)
{
    double height = patch->radius + patch->length * sin(patch->lean);
    patch->start = (m3Pos3){patch->middle.x + patch->x, patch->top + height + patch->above,
                            patch->middle.z + patch->z};
    patch->body = SearchBody(world, m3_dynamicBody, patch->start, s_upright);
    if (patch->lean > 1.57)
    {
        m3MotionLocks locks = {0};
        locks.angularX = locks.angularY = locks.angularZ = true;
        m3Body_SetMotionLocks(world, patch->body, locks);
    }
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = sliding ? 0.0f : def.friction;
    AddRound(world, patch->body, &def, patch->radius, PatchEnd(patch));
}

static m3World* PatchWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 2 * PATCHES + 8;
    def.shapeCapacity = 9 * PATCHES + 8;
    def.meshCapacity = 8 * PATCHES;
    return SearchWorld(&def);
}

// How deep the lowest point of a body is below a height.
static double Sunk(const m3World* world, const Patch* patch, double height)
{
    m3Quat turn = m3Body_GetRotation(world, patch->body);
    m3Vec3 end = PatchEnd(patch);
    // Only the part of the turned end that points up counts.
    double x = (double)turn.x;
    double y = (double)turn.y;
    double z = (double)turn.z;
    double w = (double)turn.w;
    double up = 2.0 * (x * y + w * z) * (double)end.x +
                (1.0 - 2.0 * (x * x + z * z)) * (double)end.y +
                2.0 * (y * z - w * x) * (double)end.z;
    return height + patch->radius + fabs(up) - m3Body_GetPosition(world, patch->body).y;
}

// How a body lies at the end.
typedef struct Rest
{
    double jitter; // what its speed changed by in the last two seconds
    double sunk;
    double moved;
} Rest;

static void ComeToRest(m3World* world, Patch patches[PATCHES], Rest rests[PATCHES])
{
    static m3Vec3 before[PATCHES];
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        SetOnPatch(world, &patches[i], false);
        rests[i].jitter = 0.0;
    }
    SearchSteps(world, 360);
    for (int32_t step = 0; step < 120; ++step)
    {
        for (int32_t i = 0; i < PATCHES; ++i)
        {
            m3Vec3 v = m3Body_GetLinearVelocity(world, patches[i].body);
            rests[i].jitter += step > 0 ? (double)m3Length3(m3Sub3(v, before[i])) : 0.0;
            before[i] = v;
        }
        SearchSteps(world, 1);
    }
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        m3Pos3 at = m3Body_GetPosition(world, p->body);
        rests[i].sunk = Sunk(world, p, p->low);
        rests[i].moved = hypot(at.x - p->start.x, at.z - p->start.z);
    }
}

// At rest: no body sinks, and one that comes to rest on the same ground
// without a seam does so with them, and is moved no farther. One that leans
// falls over, and one set on a step can roll off it: those go on as long as
// they like, on either ground.
static void RestOn(SearchTally* tally, uint64_t seed, int32_t scene, bool lines)
{
    static Patch patches[PATCHES];
    static TileKind kinds[PATCHES][4];
    static Rest rests[2][PATCHES];
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + (lines ? 500000u : 0u));
    m3World* worlds[2] = {PatchWorld(), PatchWorld()};
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        memset(&patches[i], 0, sizeof(patches[i]));
        AddPatchGround(worlds[0], &random, i, 0.3, &patches[i], kinds[i]);
        LayTiles(worlds[1], &patches[i], kinds[i], true);
        PickRound(&random, &patches[i]);
        if (lines)
        {
            OntoLine(&random, &patches[i]);
        }
    }
    for (int32_t k = 0; k < 2; ++k)
    {
        ComeToRest(worlds[k], patches, rests[k]);
        m3DestroyWorld(worlds[k]);
    }
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        const Rest* a = &rests[0][i];
        const Rest* o = &rests[1][i];
        bool rested = o->jitter <= 0.05 && o->moved <= 0.005;
        double restless = SearchMost(a->jitter / 0.1, a->moved / 0.01);
        SearchCount(tally, SearchMost(rested ? restless : 0.0, a->sunk / 0.002), !(a->sunk <= 0.02),
                    "scene %d body %d: jitter %.2f m/s, sunk %.1f mm, moved %.1f mm (%.1f without "
                    "seams); radius %.3f length %.3f lean %.2f turn %.2f at %.3f %.3f, steps of "
                    "%.1f mm, tiles %s",
                    scene, i, a->jitter, 1e3 * a->sunk, 1e3 * a->moved, 1e3 * o->moved, p->radius,
                    p->length, p->lean, p->turn, p->x, p->z, 1e3 * (p->top - p->low),
                    TileNames(kinds[i]));
    }
}

static void Resting(SearchTally* tally, uint64_t seed, int32_t scene)
{
    RestOn(tally, seed, scene, false);
}

static void OnLines(SearchTally* tally, uint64_t seed, int32_t scene)
{
    RestOn(tally, seed, scene, true);
}

// Crossing: a body without friction goes over the point where four tiles
// meet, fast enough to be past it when the scene ends.
#define CROSSING_STEPS 300

static void Launch(SearchRandom* random, Patch* patch)
{
    double way = SearchBetween(random, 0.0, 6.2832);
    double speed = pow(10.0, SearchBetween(random, -0.3, 1.0));
    double back = SearchBetween(random, 0.2, 0.8) + patch->radius + patch->length;
    double whole = back + 2.0 + 2.0 * (patch->radius + patch->length);
    speed = fmax(speed, 1.3 * 60.0 * whole / CROSSING_STEPS);
    patch->speedX = speed * cos(way);
    patch->speedZ = speed * sin(way);
    patch->x -= cos(way) * back;
    patch->z -= sin(way) * back;
    patch->lean = patch->lean > 0.0 ? 1.5708 : 0.0;
}

// The same for a body that comes down beside the point: it can be over the
// next tile when it lands.
static void Throw(SearchRandom* random, Patch* patch)
{
    double way = SearchBetween(random, 0.0, 6.2832);
    double speed = pow(10.0, SearchBetween(random, 0.0, 1.08));
    double back = SearchBetween(random, 0.0, 0.25);
    double whole = back + 2.0 + 2.0 * (patch->radius + patch->length);
    speed = fmax(speed, 1.3 * 60.0 * whole / CROSSING_STEPS);
    patch->speedX = speed * cos(way);
    patch->speedZ = speed * sin(way);
    patch->fall = speed * SearchBetween(random, 0.0, 0.6);
    patch->above = SearchBetween(random, 0.0, 0.03);
    patch->x -= cos(way) * back;
    patch->z -= sin(way) * back;
    patch->lean = patch->lean > 0.0 ? 1.5708 : 0.0;
}

typedef struct Crossed
{
    bool over;
    m3Vec3 velocity;
    double hop;
    double dip;
    double lost; // of its speed, and aside, as shares of it
    double aside;
} Crossed;

static void WatchCrossing(const m3World* world, const Patch* patch, bool last, Crossed* crossed)
{
    if (crossed->over)
    {
        return;
    }
    m3Pos3 at = m3Body_GetPosition(world, patch->body);
    double x = at.x - patch->middle.x;
    double z = at.z - patch->middle.z;
    double along = (x * patch->speedX + z * patch->speedZ) / hypot(patch->speedX, patch->speedZ);
    if (last || along > 2.0 + patch->radius + patch->length || fabs(x) > 6.0 || fabs(z) > 6.0)
    {
        crossed->over = true;
        crossed->velocity = m3Body_GetLinearVelocity(world, patch->body);
        return;
    }
    double rest = patch->radius + (patch->lean > 1.57 ? patch->length : 0.0);
    crossed->hop = fmax(crossed->hop, at.y - rest - patch->top);
    crossed->dip = fmax(crossed->dip, patch->low + rest - at.y);
}

// Sends bodies over the tiles and watches them.
// Sends the bodies over the tiles, after some steps in which they settle.
static void CrossTiles(m3World* world, int32_t settle, Patch patches[PATCHES],
                       Crossed crossed[PATCHES])
{
    memset(crossed, 0, PATCHES * sizeof(crossed[0]));
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        SetOnPatch(world, &patches[i], true);
    }
    SearchSteps(world, settle);
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        m3Vec3 v = {(float)p->speedX, (float)(0.0 - p->fall), (float)p->speedZ};
        m3Body_SetLinearVelocity(world, patches[i].body, v);
    }
    for (int32_t step = 0; step < CROSSING_STEPS; ++step)
    {
        SearchSteps(world, 1);
        for (int32_t i = 0; i < PATCHES; ++i)
        {
            WatchCrossing(world, &patches[i], step == CROSSING_STEPS - 1, &crossed[i]);
        }
    }
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        Crossed* c = &crossed[i];
        double square = p->speedX * p->speedX + p->speedZ * p->speedZ;
        double x = (double)c->velocity.x;
        double z = (double)c->velocity.z;
        c->lost = 1.0 - (x * p->speedX + z * p->speedZ) / square;
        c->aside = fabs(x * p->speedZ - z * p->speedX) / square;
    }
}

// On level tiles it keeps its speed, its way and its height.
static void Crossing(SearchTally* tally, uint64_t seed, int32_t scene)
{
    static Patch patches[PATCHES];
    static TileKind kinds[PATCHES][4];
    static Crossed crossed[PATCHES];
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 900000u);
    m3World* world = PatchWorld();
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        memset(&patches[i], 0, sizeof(patches[i]));
        AddPatchGround(world, &random, i, 1.0, &patches[i], kinds[i]);
        PickRound(&random, &patches[i]);
        Launch(&random, &patches[i]);
    }
    CrossTiles(world, 20, patches, crossed);
    m3DestroyWorld(world);
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        const Crossed* c = &crossed[i];
        tally->highest = fmax(tally->highest, c->hop);
        SearchCount(tally,
                    SearchMost(SearchMost(c->lost, c->aside) / 0.02,
                               SearchMost(c->hop / 0.003, c->dip / 0.005)),
                    c->dip > 0.5 * p->radius,
                    "scene %d body %d: lost %.0f %%, aside %.0f %%, hop %.0f mm, dip %.1f mm; "
                    "radius %.3f length %.3f lean %.2f turn %.2f, %.2f m/s, tiles %s",
                    scene, i, 100.0 * c->lost, 100.0 * c->aside, 1e3 * c->hop, 1e3 * c->dip,
                    p->radius, p->length, p->lean, p->turn, hypot(p->speedX, p->speedZ),
                    TileNames(kinds[i]));
    }
}

// Where the tiles differ in height the steps take speed and throw bodies up,
// and a body that lands gets into the ground a little. How much is not asked
// here, but that it is no more than on the same steps without a seam.
static void AgainstSeamless(SearchTally* tally, SearchRandom random, int32_t scene, bool landing)
{
    static Patch patches[PATCHES];
    static TileKind kinds[PATCHES][4];
    static Crossed crossed[2][PATCHES];
    m3World* worlds[2] = {PatchWorld(), PatchWorld()};
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        memset(&patches[i], 0, sizeof(patches[i]));
        AddPatchGround(worlds[0], &random, i, landing ? 0.5 : 0.0, &patches[i], kinds[i]);
        LayTiles(worlds[1], &patches[i], kinds[i], true);
        PickRound(&random, &patches[i]);
        if (landing)
        {
            Throw(&random, &patches[i]);
        }
        else
        {
            Launch(&random, &patches[i]);
        }
    }
    for (int32_t k = 0; k < 2; ++k)
    {
        CrossTiles(worlds[k], landing ? 0 : 20, patches, crossed[k]);
        m3DestroyWorld(worlds[k]);
    }
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        const Crossed* c = &crossed[0][i];
        const Crossed* o = &crossed[1][i];
        double worse = SearchMost(c->lost - o->lost, c->aside - o->aside);
        tally->highest = fmax(tally->highest, c->hop - o->hop);
        SearchCount(tally,
                    SearchMost(worse / 0.05,
                               SearchMost((c->hop - o->hop) / 0.01, (c->dip - o->dip) / 0.005)),
                    c->dip > 0.5 * p->radius,
                    "scene %d body %d: lost %.0f %% (%.0f without seams), aside %.0f %% (%.0f), "
                    "hop %.0f mm (%.0f); radius %.3f length %.3f lean %.2f turn %.2f, %.2f m/s, "
                    "steps of %.1f mm, tiles %s",
                    scene, i, 100.0 * c->lost, 100.0 * o->lost, 100.0 * c->aside, 100.0 * o->aside,
                    1e3 * c->hop, 1e3 * o->hop, p->radius, p->length, p->lean, p->turn,
                    hypot(p->speedX, p->speedZ), 1e3 * (p->top - p->low), TileNames(kinds[i]));
    }
}

static void Steps(SearchTally* tally, uint64_t seed, int32_t scene)
{
    AgainstSeamless(tally, SearchSeed(seed, (uint64_t)scene + 4500000u), scene, false);
}

static void Landing(SearchTally* tally, uint64_t seed, int32_t scene)
{
    AgainstSeamless(tally, SearchSeed(seed, (uint64_t)scene + 5400000u), scene, true);
}

// Beside a belt: a body whose middle is on a still tile and that reaches
// over the edge of a running one, but does not touch it, stays where it is.
static void Belts(SearchTally* tally, uint64_t seed, int32_t scene)
{
    static Patch patches[PATCHES];
    static TileKind kinds[PATCHES][4];
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 1300000u);
    m3World* world = PatchWorld();
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        Patch* p = &patches[i];
        memset(p, 0, sizeof(*p));
        p->middle = PatchMiddle(i);
        m3BodyId ground = SearchBody(world, m3_staticBody, p->middle, s_upright);
        kinds[i][0] = kinds[i][2] = (TileKind)SearchPick(&random, TILE_KINDS);
        kinds[i][1] = kinds[i][3] = (TileKind)SearchPick(&random, TILE_KINDS);
        p->top = SearchChance(&random, 0.4) ? 0.0 : SearchBetween(&random, 0.0, 0.0045);
        Tile still = {kinds[i][0], -4.0, 0.0, 0.0, 4.0, 4.0, 0.0};
        Tile belt = {kinds[i][1], 4.0, p->top, 0.0, 4.0, 4.0, 1.0};
        (void)AddTile(world, ground, &still);
        (void)AddTile(world, ground, &belt);
        PickRound(&random, p);
        p->lean = SearchChance(&random, 0.3) ? 1.5708 : 0.0;
        double reach = p->lean > 0.0 ? 0.0 : p->length * fabs(cos(p->turn));
        // Closer to the border its round side would be in the belt's edge.
        double clear = sqrt(2.0 * p->radius * (p->top + 0.0001));
        p->x = -reach - SearchBetween(&random, clear, sqrt(0.04 * p->radius));
        p->z = SearchBetween(&random, -1.0, 1.0);
        double top = p->top;
        p->top = -0.001; // set down on the still tile, whose top is at zero
        SetOnPatch(world, p, false);
        p->top = top;
    }
    SearchSteps(world, 180);
    for (int32_t i = 0; i < PATCHES; ++i)
    {
        const Patch* p = &patches[i];
        m3Pos3 at = m3Body_GetPosition(world, p->body);
        double moved = hypot(at.x - p->start.x, at.z - p->start.z);
        double off = fabs(at.y - p->start.y);
        SearchCount(tally, SearchMost(moved / 0.005, off / 0.002), !(moved <= 0.02 && off <= 0.02),
                    "scene %d body %d: pulled %.0f mm, %.1f mm off its height; radius %.3f length "
                    "%.3f lean %.2f turn %.2f "
                    "at %.3f, belt %.1f mm higher, tiles %s",
                    scene, i, 1e3 * moved, 1e3 * off, p->radius, p->length, p->lean, p->turn, p->x,
                    1e3 * p->top, TileNames(kinds[i]));
    }
    m3DestroyWorld(world);
}

// Fast balls: 3 to 20 cm in radius, 30 to 50 m/s, rolled along 60 m of
// level tiles or thrown flat at them.
#define BALLS 40

static void FastBalls(SearchTally* tally, uint64_t seed, int32_t scene)
{
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 1700000u);
    TileKind kind = (TileKind)(scene % TILE_KINDS);
    bool thrown = scene / TILE_KINDS % 2 != 0;
    m3WorldDef def = m3DefaultWorldDef();
    def.meshCapacity = 40;
    def.enableSleep = false;
    m3World* world = SearchWorld(&def);
    m3BodyId ground = SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, s_upright);
    for (int32_t i = 0; i < 34; ++i)
    {
        Tile tile = {kind, 2.0 * i + 1.0, 0.0, 0.0, 1.0, kind == TILE_FIELD ? 1.0 : 12.0, 0.0};
        (void)AddTile(world, ground, &tile);
    }
    // A field's cells are square, so its tiles are short and carry fewer.
    int32_t count = kind == TILE_FIELD ? 4 : BALLS;
    m3BodyId balls[BALLS];
    double radius[BALLS];
    double speed[BALLS];
    double deepest[BALLS] = {0};
    double hop[BALLS] = {0};
    double kept[BALLS];
    for (int32_t i = 0; i < count; ++i)
    {
        radius[i] = SearchBetween(&random, 0.03, 0.2);
        speed[i] = SearchBetween(&random, 30.0, 50.0);
        kept[i] = -1.0;
        double height = thrown ? SearchBetween(&random, 0.0, 0.5) : 0.0;
        double z = kind == TILE_FIELD ? -0.6 + 0.4 * i : -9.75 + 0.5 * i;
        m3Pos3 at = {SearchBetween(&random, 0.5, 1.5), radius[i] + height, z};
        balls[i] = SearchBody(world, m3_dynamicBody, at, s_upright);
        float down = thrown ? (float)-SearchBetween(&random, 1.0, 25.0) : 0.0f;
        m3Body_SetLinearVelocity(world, balls[i], (m3Vec3){(float)speed[i], down, 0.0f});
        m3Vec3 spin = {0.0f, 0.0f, thrown ? 0.0f : (float)(-speed[i] / radius[i])};
        m3Body_SetAngularVelocity(world, balls[i], spin);
        m3ShapeDef loose = SearchLoose();
        loose.friction = thrown ? 0.0f : loose.friction;
        AddRound(world, balls[i], &loose, radius[i], (m3Vec3){0.0f, 0.0f, 0.0f});
    }
    for (int32_t step = 0; step < 130; ++step)
    {
        SearchSteps(world, 1);
        for (int32_t i = 0; i < count; ++i)
        {
            m3Pos3 at = m3Body_GetPosition(world, balls[i]);
            if (kept[i] >= 0.0)
            {
                continue;
            }
            if (at.x > 66.0 || step == 129)
            {
                kept[i] = fmax(0.0, (double)m3Body_GetLinearVelocity(world, balls[i]).x / speed[i]);
                continue;
            }
            deepest[i] = fmax(deepest[i], -at.y);
            hop[i] = fmax(hop[i], thrown ? 0.0 : at.y - radius[i]);
        }
    }
    for (int32_t i = 0; i < count; ++i)
    {
        tally->highest = fmax(tally->highest, hop[i]);
        SearchCount(
            tally, SearchMost((1.0 - kept[i]) / 0.5, hop[i] / 0.1), deepest[i] > radius[i],
            "scene %d ball %d: kept %.0f %% of %.1f m/s, hop %.0f mm, middle at most %.0f mm "
            "below the ground; radius %.3f, %s on %c",
            scene, i, 100.0 * kept[i], speed[i], 1e3 * hop[i], 1e3 * deepest[i], radius[i],
            thrown ? "thrown" : "rolled", "bmf"[kind]);
    }
    m3DestroyWorld(world);
}

// Borders: a capsule held in its place 1 mm deep in one tile's edge while it
// reaches over a neighbor 2.4 mm lower has a contact with the higher one.
static void Borders(SearchTally* tally, uint64_t seed, int32_t scene)
{
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 2100000u);
    TileKind kind = (TileKind)(scene % TILE_KINDS);
    m3WorldDef def = m3DefaultWorldDef();
    def.enableSleep = false;
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = SearchWorld(&def);
    m3BodyId ground = SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, s_upright);
    Tile higher = {kind, 2.0, 0.0, 0.0, 2.0, 2.0, 0.0};
    Tile lower = {kind, -2.0, -0.0024, 0.0, 2.0, 2.0, 0.0};
    m3ShapeId top = AddTile(world, ground, &higher);
    (void)AddTile(world, ground, &lower);
    for (int32_t i = 0; i < 200; ++i)
    {
        double radius = pow(10.0, SearchBetween(&random, -1.3, -0.2));
        double length = radius * SearchBetween(&random, 0.2, 3.0);
        double turn = 1.5708 - pow(10.0, SearchBetween(&random, -3.0, -0.5));
        turn = SearchChance(&random, 0.5) ? -turn : turn;
        double lean = SearchBetween(&random, -0.03, 0.03);
        double over = SearchBetween(&random, 0.0, 0.9);
        m3Vec3 end = {(float)(length * cos(lean) * cos(turn)), (float)(length * sin(lean)),
                      (float)(length * cos(lean) * sin(turn))};
        // The core passes over the border at a share of its half length.
        double x = -(double)end.x * (1.0 - over);
        double y = radius / cos(lean) - 0.001 - (1.0 - over) * (double)end.y;
        m3Pos3 at = {x, y, SearchBetween(&random, -0.15, 0.15)};
        m3BodyId body = SearchBody(world, m3_dynamicBody, at, s_upright);
        m3ShapeDef shape = m3DefaultShapeDef();
        AddRound(world, body, &shape, radius, end);
        m3MotionLocks locks = {true, true, true, true, true, true};
        m3Body_SetMotionLocks(world, body, locks);
        SearchSteps(world, 2);
        m3ContactData contacts[4];
        int32_t count = m3Body_GetContactData(world, body, contacts, 4);
        double deepest = 0.0;
        bool found = false;
        for (int32_t c = 0; c < count && c < 4; ++c)
        {
            bool ours = contacts[c].shapeIdA.index1 == top.index1;
            for (int32_t k = 0; ours && k < contacts[c].pointCount; ++k)
            {
                found = true;
                deepest = fmax(deepest, -(double)contacts[c].separations[k]);
            }
        }
        double wanted = lean < 0.0 ? 0.001 - over * (double)end.y : 0.001;
        SearchCount(tally, (wanted - deepest) / 0.002, !found,
                    "scene %d pose %d: %s, %.1f mm deep in place of %.1f; radius %.3f length %.3f "
                    "turn %.4f lean %.4f over %.2f, tiles %c",
                    scene, i, found ? "a contact" : "no contact", 1e3 * deepest, 1e3 * wanted,
                    radius, length, turn, lean, over, "bmf"[kind]);
        SearchCheck(m3DestroyBody(world, body));
    }
    m3DestroyWorld(world);
}

// The groups, the file's limits and the command line.

typedef struct Group
{
    const char* name;
    SearchScene* scene;
    int32_t scenes;
} Group;

static const Group s_groups[] = {
    {"crossing", Crossing, 100}, {"steps", Steps, 100},          {"landing", Landing, 100},
    {"resting", Resting, 100},   {"lines", OnLines, 100},        {"belts", Belts, 40},
    {"balls", FastBalls, 60},    {"borders", Borders, 150},      {"cavities", SearchCavities, 90},
    {"edges", SearchEdges, 180}, {"sliding", SearchSliding, 90}, {"pits", SearchPits, 90},
    {"buried", SearchBuried, 5}, {"rough", SearchRough, 240},    {"deep", SearchDeep, 240},
    {"long", SearchLong, 240},   {"movers", SearchMovers, 200},
};

#define GROUPS ((int32_t)(sizeof(s_groups) / sizeof(s_groups[0])))

// What a group finds from seed to seed: the mean and the standard deviation.
typedef struct Spread
{
    double mean;
    double deviation;
} Spread;

// A line of the file: a group, what seed 1 finds, its faults and its harms,
// and from seed to seed its faults, its harms and its highest hop in
// millimeters.
typedef struct Limits
{
    int32_t faultsOfOne;
    int32_t harmsOfOne;
    Spread faults;
    Spread harms;
    Spread highest;
} Limits;

// A seed goes over the mean by more than four deviations in far less than
// one of a thousand runs; a change that makes something worse goes on doing
// so. The one more is for what comes once in some seeds, where a second is no
// wonder yet. What no seed brought is not allowed at all.
static double Allowed(Spread spread)
{
    return spread.deviation > 0.0 ? spread.mean + 4.0 * spread.deviation + 1.0 : spread.mean;
}

// Hops of less than this, in millimeters, are no fault in any group.
#define LEAST_HOP 30.0

static bool ReadLimits(const char* path, const char* group, Limits* out)
{
    FILE* file = fopen(path, "r");
    char line[256];
    bool found = false;
    while (file != NULL && !found && fgets(line, (int)sizeof(line), file) != NULL)
    {
        char name[32];
        found =
            sscanf(line, "%31s %d %d %lf %lf %lf %lf %lf %lf", name, &out->faultsOfOne,
                   &out->harmsOfOne, &out->faults.mean, &out->faults.deviation, &out->harms.mean,
                   &out->harms.deviation, &out->highest.mean, &out->highest.deviation) == 9 &&
            strcmp(name, group) == 0;
    }
    if (file != NULL)
    {
        (void)fclose(file);
    }
    return found;
}

// Seed 1 has the same bodies on every change, so a group finds what the file
// says to the last one. A seed of its own only has to stay within the bounds.
static int Compare(const SearchTally* tally, const Limits* limits, const char* name, uint64_t seed)
{
    double hop = fmax(Allowed(limits->highest), LEAST_HOP);
    bool worse = tally->faults > Allowed(limits->faults) || tally->harms > Allowed(limits->harms) ||
                 1e3 * tally->highest > hop;
    bool other =
        seed == 1 && (tally->faults != limits->faultsOfOne || tally->harms != limits->harmsOfOne);
    printf("%s: %s, up to %.1f faults, %.1f harms and %.0f mm\n", name,
           worse ? "WORSE than the file allows" : "ok", Allowed(limits->faults),
           Allowed(limits->harms), hop);
    if (other)
    {
        printf("%s: OTHER than the file, which has %d faults and %d harms for seed 1. If the "
               "change means to, measure the line anew\n",
               name, (int)limits->faultsOfOne, (int)limits->harmsOfOne);
    }
    if (tally->faults < limits->faults.mean - 4.0 * limits->faults.deviation)
    {
        printf("%s: better than the file, whose line is due\n", name);
    }
    return worse || other ? 1 : 0;
}

static void Search(const Group* group, uint64_t seed, SearchTally* tally)
{
    memset(tally, 0, sizeof(*tally));
    for (int32_t i = 0; i < group->scenes; ++i)
    {
        group->scene(tally, seed, i);
    }
}

static int RunGroup(const Group* group, uint64_t seed, const char* path)
{
    static SearchTally tally;
    Limits limits;
    if (path != NULL && !ReadLimits(path, group->name, &limits))
    {
        printf("%s: no line for it in %s\n", group->name, path);
        return 2;
    }
    Search(group, seed, &tally);
    printf("%s, seed %d: %d bodies, %d faults, %d harms, highest %.0f mm\n", group->name, (int)seed,
           (int)tally.bodies, (int)tally.faults, (int)tally.harms, 1e3 * tally.highest);
    for (int32_t i = 0; i < SEARCH_WORST && tally.worst[i].score > 0.0; ++i)
    {
        printf("  %s%s\n", tally.worst[i].score >= 1.0e6 ? "HARM " : "", tally.worst[i].what);
    }
    if (s_restores)
    {
        printf("%s: %lld steps restored\n", group->name, (long long)s_restored);
    }
    return path != NULL ? Compare(&tally, &limits, group->name, seed) : 0;
}

#define SEEDS 30

static Spread SpreadOf(const double values[SEEDS])
{
    double sum = 0.0;
    double squares = 0.0;
    for (int32_t i = 0; i < SEEDS; ++i)
    {
        sum += values[i];
    }
    for (int32_t i = 0; i < SEEDS; ++i)
    {
        double off = values[i] - sum / SEEDS;
        squares += off * off;
    }
    return (Spread){sum / SEEDS, sqrt(squares / (SEEDS - 1))};
}

static int MeasureGroup(const Group* group)
{
    static SearchTally tally;
    double faults[SEEDS];
    double harms[SEEDS];
    double highest[SEEDS];
    for (int32_t i = 0; i < SEEDS; ++i)
    {
        Search(group, (uint64_t)i + 1, &tally);
        faults[i] = tally.faults;
        harms[i] = tally.harms;
        highest[i] = 1e3 * tally.highest;
    }
    Spread f = SpreadOf(faults);
    Spread h = SpreadOf(harms);
    Spread up = SpreadOf(highest);
    printf("%s %.0f %.0f %.2f %.2f %.2f %.2f %.0f %.0f\n", group->name, faults[0], harms[0], f.mean,
           f.deviation, h.mean, h.deviation, up.mean, up.deviation);
    return 0;
}

int main(int argc, char** argv)
{
    if (argc == 2 && strcmp(argv[1], "list") == 0)
    {
        for (int32_t i = 0; i < GROUPS; ++i)
        {
            printf("%s\n", s_groups[i].name);
        }
        return 0;
    }
    bool check = (argc == 4 || argc == 5) && strcmp(argv[2], "check") == 0;
    for (int32_t i = 0; i < GROUPS && argc >= 2 && (check || argc <= 4); ++i)
    {
        if (strcmp(argv[1], s_groups[i].name) == 0)
        {
            if (argc == 3 && strcmp(argv[2], "measure") == 0)
            {
                return MeasureGroup(&s_groups[i]);
            }
            s_restores = argc == 4 && strcmp(argv[3], "restore") == 0 && !check;
            const char* given = check && argc == 5 ? argv[4] : !check && argc >= 3 ? argv[2] : "1";
            uint64_t seed = strtoull(given, NULL, 10);
            return RunGroup(&s_groups[i], seed, check ? argv[3] : NULL);
        }
    }
    printf("usage: ground_search list | <group> [seed] | <group> check <file> [seed] | "
           "<group> <seed> restore | <group> measure\n");
    return 2;
}
