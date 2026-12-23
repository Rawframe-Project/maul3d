// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The part of a shape below a plane, m3Shape_GetSubmergedPart: against
// shapes whose answer is known and a count of points, whole against its
// parts, and what it refuses.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/maul3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846

enum
{
    KINDS = 5
};

static const m3Vec3 s_up = {0.0f, 1.0f, 0.0f};

typedef struct Float
{
    m3World* world;
    m3BodyId body;
    m3ShapeId shape;
} Float;

// A box of 4 by 1 by 2 m, a cylinder, a wedge, a ball or a capsule on a
// body of its own.
static Float NewFloat(int32_t kind, m3Pos3 at, m3Quat rotation)
{
    m3WorldDef worldDef = m3DefaultWorldDef();
    worldDef.bodyCapacity = 4;
    worldDef.shapeCapacity = 4;
    Float f = {NewWorld(&worldDef), m3_nullBodyId, m3_nullShapeId};
    m3BodyDef def = m3DefaultBodyDef();
    def.type = m3_dynamicBody;
    def.position = at;
    def.rotation = rotation;
    f.body = NewBody(f.world, &def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Cylinder can = {{0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.5f};
    m3Vec3 wedge[6] = {{0.0f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, {0.0f, 2.0f, 0.0f},
                       {0.0f, 0.0f, 1.0f}, {3.0f, 0.0f, 1.0f}, {0.0f, 2.0f, 1.0f}};
    m3Sphere ball = {{0.5f, 0.0f, 0.0f}, 0.75f};
    m3Capsule rod = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.5f, 0.0f}, 0.4f};
    switch (kind)
    {
    case 0:
        f.shape = NewBoxShape(f.world, f.body, &sd, (m3Vec3){2.0f, 0.5f, 1.0f});
        break;
    case 1:
        CHECK(m3CreateCylinderShape(f.world, f.body, &sd, &can, 16, &f.shape) == m3_success,
              "the cylinder creates");
        break;
    case 2:
        f.shape = NewHullShape(f.world, f.body, &sd, wedge, 6);
        break;
    case 3:
        f.shape = NewSphereShape(f.world, f.body, &sd, &ball);
        break;
    default:
        f.shape = NewCapsuleShape(f.world, f.body, &sd, &rod);
        break;
    }
    return f;
}

static m3SubmergedPart Ask(const Float* f, m3Pos3 surface, m3Vec3 up, const m3Slab* slab)
{
    m3SubmergedPart part;
    CHECK(m3Shape_GetSubmergedPart(f->world, f->shape, surface, up, slab, &part) == m3_success,
          "the question is answered");
    return part;
}

static bool Near(double a, double b, double by)
{
    return fabs(a - b) <= by;
}

static bool NearPos(m3Pos3 a, m3Pos3 b, double by)
{
    return Near(a.x, b.x, by) && Near(a.y, b.y, by) && Near(a.z, b.z, by);
}

static const m3Quat s_level = {0.0f, 0.0f, 0.0f, 1.0f};

static m3Quat Askew(void)
{
    return m3NormalizeQuat((m3Quat){0.3f, -0.2f, 0.5f, 1.0f});
}

// Shapes whose answer is known.
static void TestKnownParts(void)
{
    Float box = NewFloat(0, (m3Pos3){10.0, 5.0, -3.0}, s_level);
    m3SubmergedPart p = Ask(&box, (m3Pos3){0.0, 4.75, 0.0}, s_up, NULL);
    CHECK(Near((double)p.volume, 2.0, 1e-5) && Near((double)p.wholeVolume, 8.0, 1e-5) &&
              Near((double)p.area, 8.0, 1e-5),
          "a quarter of the box");
    CHECK(NearPos(p.center, (m3Pos3){10.0, 4.625, -3.0}, 1e-6), "its middle");
    // Through two edges of the box: half of it, a wedge.
    p = Ask(&box, (m3Pos3){10.0, 5.0, -3.0}, (m3Vec3){1.0f, 4.0f, 0.0f}, NULL);
    CHECK(Near((double)p.volume, 4.0, 1e-5) && Near((double)p.area, 2.0 * sqrt(17.0), 1e-5) &&
              NearPos(p.center, (m3Pos3){10.0 - 2.0 / 3.0, 5.0 - 1.0 / 6.0, -3.0}, 1e-6),
          "the half below a diagonal");
    m3DestroyWorld(box.world);

    Float ball = NewFloat(3, (m3Pos3){0.0, 0.0, 0.0}, s_level);
    double r = 0.75;
    p = Ask(&ball, (m3Pos3){0.0, 0.0, 0.0}, s_up, NULL);
    CHECK(Near((double)p.volume, 2.0 / 3.0 * PI * r * r * r, 1e-6) &&
              Near((double)p.area, PI * r * r, 1e-6) &&
              NearPos(p.center, (m3Pos3){0.5, -0.375 * r, 0.0}, 1e-6),
          "half a ball");
    m3DestroyWorld(ball.world);

    // A capsule on end, its lower ball and a meter of its shaft below.
    Float rod = NewFloat(4, (m3Pos3){0.0, 0.0, 0.0}, s_level);
    m3Vec3 axis = {2.0f, 0.5f, 0.0f};
    double length = sqrt(4.25);
    m3Pos3 cut = {-1.0 + 2.0 / length, 0.5 / length, 0.0};
    p = Ask(&rod, cut, axis, NULL);
    CHECK(Near((double)p.volume, PI * 0.16 * (1.0 + 2.0 / 3.0 * 0.4), 1e-5) &&
              Near((double)p.area, PI * 0.16, 1e-5),
          "a capsule on end");
    // Along the axis and through it: half, with half its section.
    p = Ask(&rod, (m3Pos3){0.0, 0.25, 0.0}, (m3Vec3){0.0f, 0.0f, 2.0f}, NULL);
    CHECK(Near((double)p.volume, 0.5 * (double)p.wholeVolume, 1e-6) &&
              Near((double)p.area, PI * 0.16 + 0.8 * length, 1e-4),
          "a capsule cut along its axis");
    m3DestroyWorld(rod.world);
}

// Whether a point in the shape's frame lies in it, with room for each
// kind but the cylinder, whose sides are flat.
static bool Holds(int32_t kind, double x, double y, double z)
{
    if (kind == 0)
    {
        return fabs(x) <= 2.0 && fabs(y) <= 0.5 && fabs(z) <= 1.0;
    }
    if (kind == 2)
    {
        return x >= 0.0 && y >= 0.0 && z >= 0.0 && z <= 1.0 && x / 3.0 + y / 2.0 <= 1.0;
    }
    if (kind == 3)
    {
        return (x - 0.5) * (x - 0.5) + y * y + z * z <= 0.75 * 0.75;
    }
    double t = fmin(fmax((2.0 * (x + 1.0) + 0.5 * y) / 4.25, 0.0), 1.0);
    double dx = x + 1.0 - 2.0 * t;
    double dy = y - 0.5 * t;
    return dx * dx + dy * dy + z * z <= 0.16;
}

// Against a count of points 24 to the meter, with a slab where the
// kind takes one.
static void TestAgainstPoints(void)
{
    for (int32_t kind = 0; kind < KINDS; ++kind)
    {
        if (kind == 1)
        {
            continue;
        }
        Float f = NewFloat(kind, (m3Pos3){0.0, 0.0, 0.0}, s_level);
        m3Pos3 surface = {0.4, 0.2, 0.3};
        m3Vec3 up = {0.5f, 1.0f, -0.3f};
        m3Slab slab = {{0.3, 0.1, 0.2}, {1.0f, 0.4f, 0.7f}, -0.6f, 0.7f};
        double axis = (double)m3Length3(slab.axis);
        bool sliced = kind < 3;
        const double cell = 1.0 / 24.0; // the flat shapes hold whole cells
        double below = 0.0;
        double whole = 0.0;
        m3Pos3 sum = {0.0, 0.0, 0.0};
        for (int32_t i = 0; i < 200 * 200 * 60; ++i)
        {
            double x = cell * (i % 200 - 99.5);
            double y = cell * ((double)(i / 200 % 200) - 99.5);
            double z = cell * ((double)(i / 40000) - 29.5);
            double along = (double)slab.axis.x * (x - 0.3) + (double)slab.axis.y * (y - 0.1) +
                           (double)slab.axis.z * (z - 0.2);
            bool in =
                !sliced || (along >= (double)slab.low * axis && along <= (double)slab.high * axis);
            if (!in || !Holds(kind, x, y, z))
            {
                continue;
            }
            whole += 1.0;
            if (0.5 * (x - 0.4) + (y - 0.2) + (double)up.z * (z - 0.3) <= 0.0)
            {
                below += 1.0;
                sum = (m3Pos3){sum.x + x, sum.y + y, sum.z + z};
            }
        }
        m3SubmergedPart p = Ask(&f, surface, up, sliced ? &slab : NULL);
        double unit = cell * cell * cell;
        CHECK(Near((double)p.volume, below * unit, 0.01 * whole * unit) &&
                  Near((double)p.wholeVolume, whole * unit, 0.01 * whole * unit),
              "the volumes are those of the points inside");
        CHECK(NearPos(p.center, (m3Pos3){sum.x / below, sum.y / below, sum.z / below}, 0.01),
              "and the center is theirs");
        m3DestroyWorld(f.world);
    }
}

// A cut and the same one turned over make the whole, the area is how the
// volume grows with the water, and slices add up to it.
static void TestPartsMakeTheWhole(void)
{
    m3Pos3 far = {52000.0, -300.0, 91000.0};
    for (int32_t kind = 0; kind < KINDS; ++kind)
    {
        Float f = NewFloat(kind, far, Askew());
        m3SubmergedPart all = Ask(&f, (m3Pos3){0.0, 1.0e6, 0.0}, s_up, NULL);
        CHECK(all.volume == all.wholeVolume && all.area == 0.0f, "deep below, all of it");
        double size = (double)all.wholeVolume;
        for (int32_t i = -4; i <= 4; ++i)
        {
            m3Vec3 up = {0.2f * (float)i, 1.0f, 0.5f - 0.1f * (float)i};
            double n = (double)m3Length3(up);
            m3Pos3 c = all.center;
            m3Pos3 surface = {c.x, c.y + 0.12 * i, c.z};
            m3SubmergedPart a = Ask(&f, surface, up, NULL);
            m3SubmergedPart b = Ask(&f, surface, m3Neg3(up), NULL);
            CHECK(Near((double)a.volume + (double)b.volume, size, 1e-5 * size) &&
                      Near((double)a.area, (double)b.area, 1e-5),
                  "both sides of a plane are the whole");
            double x =
                ((double)a.volume * (a.center.x - c.x) + (double)b.volume * (b.center.x - c.x));
            double y =
                ((double)a.volume * (a.center.y - c.y) + (double)b.volume * (b.center.y - c.y));
            CHECK(Near(x, 0.0, 1e-5 * size) && Near(y, 0.0, 1e-5 * size),
                  "and so are their centers");
            double d = 1.0e-3;
            m3Pos3 high = {surface.x, surface.y + d, surface.z};
            m3Pos3 low = {surface.x, surface.y - d, surface.z};
            double grown =
                (double)Ask(&f, high, up, NULL).volume - (double)Ask(&f, low, up, NULL).volume;
            CHECK(Near(grown * n / (2.0 * d), (double)a.area, 0.01 * size + 0.01),
                  "the area is the growth");
            if (kind >= 3)
            {
                continue;
            }
            double volume = 0.0;
            double whole = 0.0;
            for (int32_t k = 0; k < 7; ++k)
            {
                m3Slab slab = {c, {1.0f, 0.3f, -0.4f}, (float)k - 3.5f, (float)k - 2.5f};
                m3SubmergedPart s = Ask(&f, surface, up, &slab);
                volume += (double)s.volume;
                whole += (double)s.wholeVolume;
            }
            CHECK(Near(volume, (double)a.volume, 1e-5 * size) && Near(whole, size, 1e-5 * size),
                  "slices add up to the whole");
        }
        m3DestroyWorld(f.world);
    }
}

// Slices of a shape from one of its ends to the other along the axis, with
// the surface through it or along its side. Each holds the same share, and
// they add up.
static void SlicesFill(const Float* f, m3Vec3 axis, float half, m3Pos3 surface, m3Vec3 up,
                       double below)
{
    enum
    {
        SLICES = 4
    };
    m3SubmergedPart whole = Ask(f, surface, up, NULL);
    double size = (double)whole.wholeVolume;
    CHECK(Near((double)whole.volume, below * size, 1e-5 * size), "the surface leaves its share");
    double volume = 0.0;
    double sum = 0.0;
    for (int32_t i = 0; i < SLICES; ++i)
    {
        float step = 2.0f * half / (float)SLICES;
        m3Slab slab = {{0.0, 0.0, 0.0}, axis, step * (float)i - half, step * (float)(i + 1) - half};
        m3SubmergedPart s = Ask(f, surface, up, &slab);
        CHECK(Near((double)s.wholeVolume, size / SLICES, 1e-5 * size), "each slice is a quarter");
        volume += (double)s.volume;
        sum += (double)s.wholeVolume;
    }
    CHECK(Near(sum, size, 1e-5 * size) && Near(volume, (double)whole.volume, 1e-5 * size),
          "slices that end on the ends add up");
}

// Planes along faces whose corners are rounded to either side of them: the
// corners of such a face are in and out in any order.
static void TestCutsAlongFaces(void)
{
    const m3Pos3 zero = {0.0, 0.0, 0.0};
    Float f = NewFloat(0, zero, s_level);
    m3ShapeDef sd = m3DefaultShapeDef();
    float more = nextafterf(5.0f, 6.0f);
    float less = nextafterf(5.0f, 4.0f);
    m3Vec3 bent[8] = {{-5.0f, -1.0f, -1.0f}, {-5.0f, -1.0f, 1.0f}, {-5.0f, 1.0f, 1.0f},
                      {-5.0f, 1.0f, -1.0f},  {more, -1.0f, -1.0f}, {less, -1.0f, 1.0f},
                      {more, 1.0f, 1.0f},    {less, 1.0f, -1.0f}};
    f.shape = NewHullShape(f.world, f.body, &sd, bent, 8);
    SlicesFill(&f, (m3Vec3){1.0f, 0.0f, 0.0f}, 5.0f, zero, s_up, 0.5);
    for (int32_t i = 0; i < 40; ++i)
    {
        m3Quat q = m3NormalizeQuat((m3Quat){0.3f + 0.05f * (float)i, 0.7f - 0.04f * (float)i, 0.4f,
                                            1.0f - 0.03f * (float)i});
        m3Vec3 axis = m3RotateVec3(q, (m3Vec3){1.0f, 0.0f, 0.0f});
        m3Vec3 side = m3RotateVec3(q, (m3Vec3){0.0f, 1.0f, 0.0f});
        float half = 1.0f + 0.13f * (float)i;
        CHECK(m3DestroyShape(f.world, f.shape) == m3_success, "the last one goes");
        if (i % 2 != 0)
        {
            m3Cylinder log = {m3MulSV3(-half, axis), m3MulSV3(half, axis), 0.6f};
            CHECK(m3CreateCylinderShape(f.world, f.body, &sd, &log, 16, &f.shape) == m3_success,
                  "a slanted cylinder");
            SlicesFill(&f, axis, half, zero, side, 0.5);
            continue;
        }
        m3Vec3 box[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            box[k] =
                m3RotateVec3(q, (m3Vec3){(k & 1) != 0 ? half : -half, (k & 2) != 0 ? 0.6f : -0.6f,
                                         (k & 4) != 0 ? 0.9f : -0.9f});
        }
        f.shape = NewHullShape(f.world, f.body, &sd, box, 8);
        m3Vec3 deck = m3MulSV3(0.6f, side);
        SlicesFill(&f, axis, half, zero, side, 0.5);
        SlicesFill(&f, axis, half, (m3Pos3){(double)deck.x, (double)deck.y, (double)deck.z}, side,
                   1.0);
    }
    m3DestroyWorld(f.world);
}

// Every answer has a center in the shape, a dry one too.
static void TestDryAndDeep(void)
{
    for (int32_t kind = 0; kind < KINDS; ++kind)
    {
        Float f = NewFloat(kind, (m3Pos3){7.0, 8.0, 9.0}, Askew());
        m3SubmergedPart deep = Ask(&f, (m3Pos3){0.0, 100.0, 0.0}, s_up, NULL);
        m3SubmergedPart dry = Ask(&f, (m3Pos3){0.0, -100.0, 0.0}, s_up, NULL);
        CHECK(dry.volume == 0.0f && dry.area == 0.0f && dry.wholeVolume == deep.wholeVolume &&
                  NearPos(dry.center, deep.center, 0.0),
              "a dry shape has its own middle");
        CHECK(deep.volume == deep.wholeVolume && deep.area == 0.0f, "a deep one is all below");
        if (kind < 3)
        {
            m3Slab beside = {{7.0, 8.0, 9.0}, {0.0f, 0.0f, 1.0f}, 50.0f, 60.0f};
            m3SubmergedPart none = Ask(&f, (m3Pos3){0.0, 100.0, 0.0}, s_up, &beside);
            CHECK(none.volume == 0.0f && none.wholeVolume == 0.0f && none.area == 0.0f &&
                      NearPos(none.center, deep.center, 0.0),
                  "a slab beside the shape holds nothing of it");
            m3Slab flat = {{7.0, 8.0, 9.0}, {0.0f, 0.0f, 1.0f}, 0.1f, 0.1f};
            none = Ask(&f, (m3Pos3){0.0, 8.0, 0.0}, s_up, &flat);
            CHECK(none.volume == 0.0f && NearPos(none.center, deep.center, 4.0),
                  "a slab without a thickness holds nothing");
        }
        m3DestroyWorld(f.world);
    }
}

static void Refused(const Float* f, m3Pos3 surface, m3Vec3 up, const m3Slab* slab, m3Result why)
{
    m3SubmergedPart part;
    memset(&part, 0x5a, sizeof(part));
    m3Result got = m3_success;
    CHECK_REFUSES(f->world,
                  got = m3Shape_GetSubmergedPart(f->world, f->shape, surface, up, slab, &part),
                  "a wrong question counts one misuse");
    CHECK(got == why, "and says why");
    CHECK(part.volume == 0.0f && part.wholeVolume == 0.0f && part.area == 0.0f &&
              part.center.x == 0.0 && part.center.y == 0.0 && part.center.z == 0.0,
          "and answers zero");
}

static void TestRefusals(void)
{
    const m3Pos3 zero = {0.0, 0.0, 0.0};
    Float f = NewFloat(0, zero, s_level);
    uint64_t before = m3World_Hash(f.world);
    m3Slab slab = {zero, {1.0f, 0.0f, 0.0f}, -1.0f, 1.0f};
    m3Slab bad;
    Refused(&f, zero, (m3Vec3){0.0f, 0.0f, 0.0f}, NULL, m3_errorInvalid);
    Refused(&f, zero, (m3Vec3){NAN, 1.0f, 0.0f}, NULL, m3_errorInvalid);
    Refused(&f, zero, (m3Vec3){0.0f, INFINITY, 0.0f}, NULL, m3_errorLimit);
    Refused(&f, (m3Pos3){0.0, (double)NAN, 0.0}, s_up, NULL, m3_errorInvalid);
    Refused(&f, (m3Pos3){0.0, nextafter(M3_POSITION_LIMIT, DBL_MAX), 0.0}, s_up, NULL,
            m3_errorLimit);
    (void)Ask(&f, (m3Pos3){0.0, M3_POSITION_LIMIT, 0.0}, s_up, NULL);
    (void)Ask(&f, zero, (m3Vec3){0.0f, FLT_MAX, 0.0f}, &slab);
    (void)Ask(&f, zero, (m3Vec3){0.0f, FLT_TRUE_MIN, 0.0f}, &slab);
    bad = slab;
    bad.axis = (m3Vec3){0.0f, 0.0f, 0.0f};
    Refused(&f, zero, s_up, &bad, m3_errorInvalid);
    bad = slab;
    bad.low = nextafterf(1.0f, 2.0f);
    Refused(&f, zero, s_up, &bad, m3_errorInvalid);
    bad = slab;
    bad.high = INFINITY;
    Refused(&f, zero, s_up, &bad, m3_errorLimit);
    bad = slab;
    bad.low = NAN;
    Refused(&f, zero, s_up, &bad, m3_errorInvalid);
    bad = slab;
    bad.origin.z = -1.1 * M3_POSITION_LIMIT;
    Refused(&f, zero, s_up, &bad, m3_errorLimit);
    CHECK_REFUSES(
        f.world,
        CHECK(m3Shape_GetSubmergedPart(f.world, f.shape, zero, s_up, NULL, NULL) == m3_errorInvalid,
              "nowhere to answer"),
        "counts one misuse");
    CHECK(m3World_Hash(f.world) == before, "a question changes nothing");

    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane plane = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3BodyDef groundDef = m3DefaultBodyDef();
    Float ground = {f.world, NewBody(f.world, &groundDef), m3_nullShapeId};
    ground.shape = NewPlaneShape(f.world, ground.body, &sd, &plane);
    Refused(&ground, zero, s_up, NULL, m3_errorInvalid);
    ground.shape = m3_nullShapeId;
    Refused(&ground, zero, s_up, NULL, m3_errorInvalid);
    CHECK(m3DestroyShape(f.world, f.shape) == m3_success, "the box goes");
    Refused(&f, zero, s_up, NULL, m3_errorStale);
    m3SubmergedPart part = {{1.0, 1.0, 1.0}, 1.0f, 1.0f, 1.0f};
    CHECK(m3Shape_GetSubmergedPart(NULL, f.shape, zero, s_up, NULL, &part) == m3_errorInvalid &&
              part.volume == 0.0f && part.center.x == 0.0,
          "a null world answers zero");
    m3DestroyWorld(f.world);
    for (int32_t kind = 3; kind < KINDS; ++kind)
    {
        Float round = NewFloat(kind, zero, s_level);
        Refused(&round, zero, s_up, &slab, m3_errorInvalid);
        m3DestroyWorld(round.world);
    }
}

// Pushed by the answer, each kind comes to rest with as much below still
// water as its density says.
static void TestFloatsAtItsDensity(void)
{
    const float density[KINDS] = {300.0f, 500.0f, 700.0f, 250.0f, 600.0f};
    for (int32_t kind = 0; kind < KINDS; ++kind)
    {
        Float f = NewFloat(kind, (m3Pos3){0.0, 0.5, 0.0}, Askew());
        CHECK(m3Shape_SetDensity(f.world, f.shape, density[kind]) == m3_success, "a density");
        m3Body_SetLinearDamping(f.world, f.body, 2.0f);
        m3Body_SetAngularDamping(f.world, f.body, 2.0f);
        m3SubmergedPart p = {{0.0, 0.0, 0.0}, 0.0f, 0.0f, 0.0f};
        for (int32_t i = 0; i < 1800; ++i)
        {
            p = Ask(&f, (m3Pos3){0.0, 0.0, 0.0}, s_up, NULL);
            m3Vec3 lift = m3MulSV3(-1000.0f * p.volume, m3World_GetGravity(f.world));
            m3Body_ApplyForceAtPoint(f.world, f.body, lift, p.center);
            (void)m3World_Step(f.world, 1.0f / 60.0f, 4);
        }
        CHECK(Near((double)(p.volume / p.wholeVolume), (double)density[kind] / 1000.0, 0.003),
              "it floats at its density");
        m3Vec3 v = m3Body_GetLinearVelocity(f.world, f.body);
        CHECK(m3Length3(v) < 0.01f, "and lies still");
        m3DestroyWorld(f.world);
    }
}

int main(void)
{
    TestKnownParts();
    TestAgainstPoints();
    TestPartsMakeTheWhole();
    TestCutsAlongFaces();
    TestDryAndDeep();
    TestRefusals();
    TestFloatsAtItsDensity();
    if (s_failures == 0)
    {
        printf("test_submerged: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
