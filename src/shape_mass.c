// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Shape mass properties and the body mass they sum to.
//
// Altered from Box3D's shape.c and body.c.
// Theirs: the least and the greatest extent of a body, which the sweeps and the sleep go
// by.
// Ours: the mass and all else.
// Their license is in LICENSES/MIT-box3d.txt.

#include "broad_phase.h"
#include "joint_lever.h"
#include "rigid_flow.h"
#include "shape.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

// Invert a symmetric positive-definite 3x3 via the adjugate, writing its
// determinant to *detOut. A singular or non-positive matrix returns zero
// (an unrotatable body).
static m3Mat3 AdjugateInverse(m3Mat3 m, float* detOut)
{
    float a = m.cx.x;
    float b = m.cy.x; // = m.cx.y by symmetry
    float c = m.cz.x;
    float d = m.cy.y;
    float e = m.cz.y;
    float f = m.cz.z;
    float co00 = d * f - e * e;
    float co01 = c * e - b * f;
    float co02 = b * e - c * d;
    float det = a * co00 + b * co01 + c * co02;
    *detOut = det;
    if (!(det > 0.0f))
    {
        return m3MakeZeroMat3();
    }
    float inv = 1.0f / det;
    m3Mat3 r;
    r.cx = (m3Vec3){co00 * inv, co01 * inv, co02 * inv};
    r.cy = (m3Vec3){co01 * inv, (a * f - c * c) * inv, (b * c - a * e) * inv};
    r.cz = (m3Vec3){co02 * inv, (b * c - a * e) * inv, (a * d - b * b) * inv};
    return r;
}

M3_NODISCARD static bool FiniteMat3(m3Mat3 m)
{
    return m3FiniteV3(m.cx) && m3FiniteV3(m.cy) && m3FiniteV3(m.cz);
}

// The adjugate works in the cube of the inertia's scale, which leaves
// float range for a body small or large enough. The direct result stands
// whenever its determinant is a normal float and every entry is finite,
// which covers every ordinary body bit for bit; otherwise the matrix is
// inverted at unit scale and the result rescaled. A body too thin even
// for that gets zero, as a singular one does.
static m3Mat3 InvertSymmetric(m3Mat3 m)
{
    float det;
    m3Mat3 direct = AdjugateInverse(m, &det);
    if (det >= FLT_MIN && det <= FLT_MAX && FiniteMat3(direct))
    {
        return direct;
    }
    float scale = m3MaxF(m.cx.x, m3MaxF(m.cy.y, m.cz.z));
    if (!(scale > 0.0f) || !(scale <= FLT_MAX))
    {
        return m3MakeZeroMat3();
    }
    float k = 1.0f / scale;
    m3Mat3 unit = {m3MulSV3(k, m.cx), m3MulSV3(k, m.cy), m3MulSV3(k, m.cz)};
    m3Mat3 r = AdjugateInverse(unit, &det);
    r = (m3Mat3){m3MulSV3(k, r.cx), m3MulSV3(k, r.cy), m3MulSV3(k, r.cz)};
    return FiniteMat3(r) ? r : m3MakeZeroMat3();
}

// Density-scaled mass, centroid, and centroid inertia of one shape.
// Returns 0 for shapes that carry no mass (planes).
// Compose a shape's mass properties through its compound offset
//: the raw props live in the SHAPE frame; the body wants
// them in ITS frame. c' = p + R c, I' = R I R^T. Identity offsets
// short-circuit: default scenes never enter the rotation.
static void ComposeMassProps(const m3MassShape* shape, m3Vec3* com, m3Mat3* inertia)
{
    if (shape->hasOffset == 0)
    {
        return;
    }
    m3Quat q = shape->localRot;
    *com = m3Add3(shape->localPos, m3RotateVec3(q, *com));
    m3Mat3 r;
    r.cx = m3RotateVec3(q, (m3Vec3){1.0f, 0.0f, 0.0f});
    r.cy = m3RotateVec3(q, (m3Vec3){0.0f, 1.0f, 0.0f});
    r.cz = m3RotateVec3(q, (m3Vec3){0.0f, 0.0f, 1.0f});
    // I' = R I R^T, built column by column: first T = I R^T, then
    // I' = R T. Columns of R^T are rows of R.
    m3Mat3 t;
    t.cx = (m3Vec3){inertia->cx.x * r.cx.x + inertia->cy.x * r.cx.y + inertia->cz.x * r.cx.z,
                    inertia->cx.y * r.cx.x + inertia->cy.y * r.cx.y + inertia->cz.y * r.cx.z,
                    inertia->cx.z * r.cx.x + inertia->cy.z * r.cx.y + inertia->cz.z * r.cx.z};
    t.cy = (m3Vec3){inertia->cx.x * r.cy.x + inertia->cy.x * r.cy.y + inertia->cz.x * r.cy.z,
                    inertia->cx.y * r.cy.x + inertia->cy.y * r.cy.y + inertia->cz.y * r.cy.z,
                    inertia->cx.z * r.cy.x + inertia->cy.z * r.cy.y + inertia->cz.z * r.cy.z};
    t.cz = (m3Vec3){inertia->cx.x * r.cz.x + inertia->cy.x * r.cz.y + inertia->cz.x * r.cz.z,
                    inertia->cx.y * r.cz.x + inertia->cy.y * r.cz.y + inertia->cz.y * r.cz.z,
                    inertia->cx.z * r.cz.x + inertia->cy.z * r.cz.y + inertia->cz.z * r.cz.z};
    inertia->cx = (m3Vec3){r.cx.x * t.cx.x + r.cy.x * t.cx.y + r.cz.x * t.cx.z,
                           r.cx.y * t.cx.x + r.cy.y * t.cx.y + r.cz.y * t.cx.z,
                           r.cx.z * t.cx.x + r.cy.z * t.cx.y + r.cz.z * t.cx.z};
    inertia->cy = (m3Vec3){r.cx.x * t.cy.x + r.cy.x * t.cy.y + r.cz.x * t.cy.z,
                           r.cx.y * t.cy.x + r.cy.y * t.cy.y + r.cz.y * t.cy.z,
                           r.cx.z * t.cy.x + r.cy.z * t.cy.y + r.cz.z * t.cy.z};
    inertia->cz = (m3Vec3){r.cx.x * t.cz.x + r.cy.x * t.cz.y + r.cz.x * t.cz.z,
                           r.cx.y * t.cz.x + r.cy.y * t.cz.y + r.cz.y * t.cz.z,
                           r.cx.z * t.cz.x + r.cy.z * t.cz.y + r.cz.z * t.cz.z};
}

// A shape's mass properties from its type, geometry and density, and for
// a hull its interned content.
static int MassPropsOf(uint8_t type, const m3ShapeGeom* geom, const m3HullData* hull, float density,
                       float* massOut, m3Vec3* comOut, m3Mat3* inertiaOut)
{
    if (type == (uint8_t)m3_sphereShape)
    {
        float r = geom->s;
        float m = density * (4.0f / 3.0f) * M3_PI * r * r * r;
        float ic = 0.4f * m * r * r;
        *massOut = m;
        *comOut = geom->v;
        *inertiaOut = m3MakeZeroMat3();
        inertiaOut->cx.x = ic;
        inertiaOut->cy.y = ic;
        inertiaOut->cz.z = ic;
        return 1;
    }
    if (type == (uint8_t)m3_capsuleShape)
    {
        // Closed form: a cylinder of length L plus two hemispheres.
        // About the COM (the segment midpoint), with u the unit axis:
        //   I = Iaxial * (u outer u) + Iperp * (Identity - u outer u)
        // because t1(x)t1 + t2(x)t2 = Identity - u(x)u for any
        // orthonormal basis {t1, u, t2}. No basis matrix needed and
        // the result is exactly symmetric. Identity - u(x)u's diagonal
        // is the sum of the other two squares, never 1 - u.x^2: the
        // perpendicular moment can dwarf the axial one by 1e8, and a
        // difference of the two would leave the axial only noise.
        m3Vec3 p1 = geom->v;
        m3Vec3 p2 = geom->v2;
        float r = geom->s;
        m3Vec3 axis = m3Sub3(p2, p1);
        float length = sqrtf(m3Dot3(axis, axis));
        // The create walls demand length > 0, but a mutated snapshot
        // writes the geometry slab directly and a zero or NaN segment
        // must not mint an inf axis here. With length zero the d
        // term below vanishes and the isotropic (sphere) inertia is
        // exactly right, so any unit stand-in axis is correct.
        m3Vec3 u = length > 0.0f ? m3MulSV3(1.0f / length, axis) : (m3Vec3){1.0f, 0.0f, 0.0f};
        float mCyl = density * M3_PI * r * r * length;
        float mSph = density * (4.0f / 3.0f) * M3_PI * r * r * r;
        float axial = 0.5f * mCyl * r * r + 0.4f * mSph * r * r;
        float perp = mCyl * (length * length / 12.0f + 0.25f * r * r) +
                     mSph * (0.4f * r * r + 0.25f * length * length + 0.375f * length * r);
        *massOut = mCyl + mSph;
        *comOut = m3MulSV3(0.5f, m3Add3(p1, p2));
        m3Mat3 ic2 = m3MakeZeroMat3();
        float xx = u.x * u.x;
        float yy = u.y * u.y;
        float zz = u.z * u.z;
        float d = axial - perp;
        ic2.cx = (m3Vec3){axial * xx + perp * (yy + zz), d * u.x * u.y, d * u.x * u.z};
        ic2.cy = (m3Vec3){d * u.x * u.y, axial * yy + perp * (xx + zz), d * u.y * u.z};
        ic2.cz = (m3Vec3){d * u.x * u.z, d * u.y * u.z, axial * zz + perp * (xx + yy)};
        *inertiaOut = ic2;
        return 1;
    }
    if (type == (uint8_t)m3_hullShape)
    {
        *massOut = density * hull->unitMass;
        *comOut = hull->unitCom;
        m3Mat3 ic = hull->unitInertiaCom;
        ic.cx = m3MulSV3(density, ic.cx);
        ic.cy = m3MulSV3(density, ic.cy);
        ic.cz = m3MulSV3(density, ic.cz);
        *inertiaOut = ic;
        return 1;
    }
    return 0;
}

// Shape s's interned hull, or NULL for a shape that holds none.
static const m3HullData* ShapeHull(const m3World* world, int32_t s)
{
    int32_t h = world->shapes.shapeHullIndex[s];
    return h >= 0 ? world->hulls.hullData[h] : NULL;
}

// Whether every principal moment of a symmetric inertia is at least
// floor: inertia - floor E is positive semidefinite exactly when all
// seven of its principal minors are non-negative. Doubles, no libm, so
// every platform decides alike.
M3_NODISCARD static bool InertiaAtLeast(const m3Mat3* ic, double floor)
{
    double a = (double)ic->cx.x - floor;
    double d = (double)ic->cy.y - floor;
    double f = (double)ic->cz.z - floor;
    double b = (double)ic->cy.x;
    double c = (double)ic->cz.x;
    double e = (double)ic->cz.y;
    double det = a * (d * f - e * e) - b * (b * f - e * c) + c * (b * e - d * c);
    return a >= 0.0 && d >= 0.0 && f >= 0.0 && a * d - b * b >= 0.0 && a * f - c * c >= 0.0 &&
           d * f - e * e >= 0.0 && det >= 0.0; // false for NaN
}

bool m3ShapeMassFloors(uint8_t type, const m3ShapeGeom* geom, const m3HullData* hull, float density,
                       double* total)
{
    float m;
    m3Vec3 c;
    m3Mat3 ic;
    if (MassPropsOf(type, geom, hull, density, &m, &c, &ic) == 0)
    {
        return true;
    }
    *total += (double)m;
    return m >= M3_MIN_MASS && InertiaAtLeast(&ic, (double)M3_MIN_INERTIA);
}

// A change to one of a body's shapes: slot takes the given type, geometry
// and density, or leaves the body when removed, or only takes a filter
// under which it can collide or not.
typedef struct ShapeChange
{
    int32_t slot;
    bool removed;
    uint8_t type;
    const m3ShapeGeom* geom;
    float density;
    bool refiltered;
    bool collides;
} ShapeChange;

M3_NODISCARD static bool LeversFit(const m3World* world, int32_t body, uint8_t type,
                                   const ShapeChange* change);

// The mass floors and ceiling over body's shapes, with slot (or -1 for
// none) taking the given type, geometry and density, and every joint on
// the body within its lever ratio at the mass that gives.
static m3MassFit MassFits(const m3World* world, int32_t body, int32_t slot, uint8_t type,
                          const m3ShapeGeom* geom, float density)
{
    double total = 0.0;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (s == slot)
        {
            if (!m3ShapeMassFloors(type, geom, ShapeHull(world, s), density, &total))
            {
                return m3_massBelowFloor;
            }
        }
        else if (!m3ShapeMassFloors(world->shapes.shapeType[s], &world->shapes.shapeGeom[s],
                                    ShapeHull(world, s), world->shapes.shapeDensity[s], &total))
        {
            return m3_massPastWorld; // a shape of a body turning dynamic
        }
    }
    if (!(total <= (double)M3_MASS_LIMIT))
    {
        return m3_massPastWorld;
    }
    ShapeChange change = {slot, false, type, geom, density, false, false};
    return LeversFit(world, body, (uint8_t)m3_dynamicBody, slot >= 0 ? &change : NULL)
               ? m3_massFits
               : m3_massPastWorld;
}

m3MassFit m3ShapeMassFit(const m3World* world, int32_t slot, uint8_t type, const m3ShapeGeom* geom,
                         float density)
{
    int32_t body = world->shapes.shapeBody[slot];
    return world->bodies.types[body] != (uint8_t)m3_dynamicBody
               ? m3_massFits
               : MassFits(world, body, slot, type, geom, density);
}

bool m3ShapeMassFits(const m3World* world, int32_t slot, uint8_t type, const m3ShapeGeom* geom,
                     float density)
{
    return m3ShapeMassFit(world, slot, type, geom, density) == m3_massFits;
}

bool m3BodyMassFits(const m3World* world, int32_t body)
{
    return MassFits(world, body, -1, 0, NULL, 0.0f) == m3_massFits;
}

// Adds one shape's inertia about the body center: I += Ic + m (|d|^2 E -
// d d^T), the full parallel axis theorem, with non-negative diagonal
// terms.
static void AddShapeInertia(m3Mat3* inertia, float m, m3Vec3 c, m3Mat3 ic, m3Vec3 center)
{
    m3Vec3 d = m3Sub3(c, center);
    float d2 = m3Dot3(d, d);
    inertia->cx.x += ic.cx.x + m * (d2 - d.x * d.x);
    inertia->cy.y += ic.cy.y + m * (d2 - d.y * d.y);
    inertia->cz.z += ic.cz.z + m * (d2 - d.z * d.z);
    inertia->cy.x += ic.cy.x - m * d.x * d.y;
    inertia->cx.y += ic.cx.y - m * d.x * d.y;
    inertia->cz.x += ic.cz.x - m * d.x * d.z;
    inertia->cx.z += ic.cx.z - m * d.x * d.z;
    inertia->cz.y += ic.cz.y - m * d.y * d.z;
    inertia->cy.z += ic.cy.z - m * d.y * d.z;
}

// The body's center of mass in a shape's own frame, where its geometry
// lives.
static m3Vec3 CenterInShapeFrame(const m3World* world, int32_t s, m3Vec3 bodyCenter)
{
    if (world->shapes.shapeHasOffset[s] == 0)
    {
        return bodyCenter;
    }
    m3Quat q = world->shapes.shapeLocalRot[s];
    m3Quat inverse = {-q.x, -q.y, -q.z, q.w};
    return m3RotateVec3(inverse, m3Sub3(bodyCenter, world->shapes.shapeLocalPos[s]));
}

// Extents drive continuous collision: the smallest is the thinnest
// measure any shape brings (motion past half of it in one step marks the
// body fast), the largest bounds the rotation arc in the sweep advance.
// Distances are rotation invariant, so each shape measures in its frame.
static void BodyExtents(const m3World* world, int32_t bodyIndex, m3Vec3 bodyCenter, float* minOut,
                        float* maxOut)
{
    float minExtent = 1.0e30f;
    float maxExtent = 0.0f;
    for (int32_t s = world->bodies.bodyShapeHead[bodyIndex]; s != -1;
         s = world->shapes.shapeNext[s])
    {
        uint8_t type = world->shapes.shapeType[s];
        if (type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape ||
            type == (uint8_t)m3_hullShape)
        {
            minExtent = m3MinF(minExtent, m3ShapeThickness(world, s));
        }
        const m3ShapeGeom* g = &world->shapes.shapeGeom[s];
        m3Vec3 center = CenterInShapeFrame(world, s, bodyCenter);
        if (type == (uint8_t)m3_sphereShape)
        {
            m3Vec3 d = m3Sub3(g->v, center);
            maxExtent = m3MaxF(maxExtent, sqrtf(m3Dot3(d, d)) + g->s);
        }
        else if (type == (uint8_t)m3_capsuleShape)
        {
            m3Vec3 d1 = m3Sub3(g->v, center);
            m3Vec3 d2 = m3Sub3(g->v2, center);
            maxExtent = m3MaxF(maxExtent, sqrtf(m3MaxF(m3Dot3(d1, d1), m3Dot3(d2, d2))) + g->s);
        }
        else if (type == (uint8_t)m3_hullShape)
        {
            const m3HullData* hull = m3ShapeHull(world, s);
            for (int32_t v = 0; v < hull->vertexCount; ++v)
            {
                m3Vec3 d = m3Sub3(hull->vertices[v], center);
                maxExtent = m3MaxF(maxExtent, sqrtf(m3Dot3(d, d)));
            }
        }
    }
    *minOut = minExtent;
    *maxOut = maxExtent;
}

// Shape s as a world holds it, with the change its context carries.
typedef struct WorldShapes
{
    const m3World* world;
    const ShapeChange* change;
} WorldShapes;

static void ReadWorldShape(const void* context, int32_t s, m3MassShape* out)
{
    const WorldShapes* shapes = (const WorldShapes*)context;
    const m3World* world = shapes->world;
    const ShapeChange* change = shapes->change;
    out->type = world->shapes.shapeType[s];
    out->geom = world->shapes.shapeGeom[s];
    out->density = world->shapes.shapeDensity[s];
    out->hull = ShapeHull(world, s);
    out->hasOffset = world->shapes.shapeHasOffset[s];
    out->localPos = world->shapes.shapeLocalPos[s];
    out->localRot = world->shapes.shapeLocalRot[s];
    out->collides = m3ShapeCanCollide(world->shapes.shapeSensor[s], world->shapes.shapeCategory[s],
                                      world->shapes.shapeMask[s], world->shapes.shapeGroup[s])
                        ? 1
                        : 0;
    out->next = world->shapes.shapeNext[s];
    if (change != NULL && s == change->slot)
    {
        if (change->refiltered)
        {
            out->collides = change->collides ? 1 : 0;
            return;
        }
        out->type = change->removed ? (uint8_t)m3_planeShape : change->type;
        out->collides = change->removed ? 0 : out->collides;
        if (!change->removed)
        {
            out->geom = *change->geom;
            out->density = change->density;
        }
    }
}

// One shape's mass properties in its body's frame; 0 for a shape that
// bears none.
static int ComposedProps(const m3MassShape* shape, float* m, m3Vec3* c, m3Mat3* ic)
{
    int got = MassPropsOf(shape->type, &shape->geom, shape->hull, shape->density, m, c, ic);
    if (got)
    {
        ComposeMassProps(shape, c, ic);
    }
    return got;
}

// Two passes: total mass and the mass-weighted center first, then the
// inertia about that center. Every term is non-negative and small, so no
// big-minus-big cancellation can occur.
m3LeverBody m3DynamicMassOf(m3MassShapeRead read, const void* context, int32_t head,
                            m3Mat3* inertiaOut, bool* massiveOut)
{
    m3LeverBody none = {1.0f, m3MakeZeroMat3(), {0.0f, 0.0f, 0.0f}};
    *inertiaOut = m3MakeZeroMat3();
    *massiveOut = false;
    float mass = 0.0f;
    m3Vec3 center = {0.0f, 0.0f, 0.0f};
    m3MassShape shape;
    for (int32_t s = head; s != -1; s = shape.next)
    {
        float m;
        m3Vec3 c;
        m3Mat3 ic;
        read(context, s, &shape);
        if (ComposedProps(&shape, &m, &c, &ic))
        {
            mass += m;
            center = m3Add3(center, m3MulSV3(m, c));
        }
    }
    // A mass below the smallest normal float has no finite inverse, so
    // such a body is treated like one whose shapes carry no mass.
    if (!(mass >= FLT_MIN))
    {
        return none;
    }
    center = m3MulSV3(1.0f / mass, center);
    m3Mat3 inertia = m3MakeZeroMat3();
    for (int32_t s = head; s != -1; s = shape.next)
    {
        float m;
        m3Vec3 c;
        m3Mat3 ic;
        read(context, s, &shape);
        if (ComposedProps(&shape, &m, &c, &ic))
        {
            AddShapeInertia(&inertia, m, c, ic, center);
        }
    }
    *inertiaOut = inertia;
    *massiveOut = true;
    m3LeverBody body = {1.0f / mass, InvertSymmetric(inertia), center};
    return body;
}

// The mass a body of this type takes from its shapes with change applied,
// as the step reads it: none for a body that does not move.
static m3LeverBody MassWith(const m3World* world, int32_t body, uint8_t type,
                            const ShapeChange* change, m3Mat3* inertiaOut, bool* massiveOut)
{
    if (type != (uint8_t)m3_dynamicBody)
    {
        m3LeverBody none = {0.0f, m3MakeZeroMat3(), {0.0f, 0.0f, 0.0f}};
        *inertiaOut = m3MakeZeroMat3();
        *massiveOut = false;
        return none;
    }
    WorldShapes shapes = {world, change};
    return m3DynamicMassOf(ReadWorldShape, &shapes, world->bodies.bodyShapeHead[body], inertiaOut,
                           massiveOut);
}

// The area a body shows the wind: its shapes' volume over twice its reach
// from its center, two thirds of the disk of a ball. Its shapes' masses
// over their densities give the volume.
static float WindArea(const m3World* world, int32_t body)
{
    WorldShapes shapes = {world, NULL};
    float volume = 0.0f;
    m3MassShape shape;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = shape.next)
    {
        float m;
        m3Vec3 c;
        m3Mat3 ic;
        ReadWorldShape(&shapes, s, &shape);
        if (ComposedProps(&shape, &m, &c, &ic) && shape.density > 0.0f)
        {
            volume += m / shape.density;
        }
    }
    float reach = world->bodies.maxExtents[body];
    return reach > 0.0f ? volume / (2.0f * reach) : 0.0f;
}

void m3DeriveMass(m3World* world, int32_t bodyIndex)
{
    // The shapes or the center changed: the body's pairs rebuild their
    // manifolds until it has sat still again (narrowphase.c).
    m3RestartStillness(world, bodyIndex);
    m3Mat3 inertia;
    bool massive;
    m3LeverBody next =
        MassWith(world, bodyIndex, world->bodies.types[bodyIndex], NULL, &inertia, &massive);
    world->bodies.invMass[bodyIndex] = next.invMass;
    world->bodies.inertiaLocal[bodyIndex] = inertia;
    m3PrincipalAxes(&inertia, &world->bodies.principalMoments[bodyIndex],
                    &world->bodies.principalFrames[bodyIndex]);
    world->bodies.invInertiaLocal[bodyIndex] = next.invInertia;
    world->bodies.localCenters[bodyIndex] = next.center;
    if (!massive)
    {
        world->bodies.minExtents[bodyIndex] = 1.0e30f;
        world->bodies.maxExtents[bodyIndex] = 0.0f;
        world->bodies.windAreas[bodyIndex] = 0.0f;
        return;
    }
    BodyExtents(world, bodyIndex, next.center, &world->bodies.minExtents[bodyIndex],
                &world->bodies.maxExtents[bodyIndex]);
    world->bodies.windAreas[bodyIndex] = WindArea(world, bodyIndex);
}

void m3RecomputeMass(m3World* world, int32_t bodyIndex)
{
    m3Vec3 was = world->bodies.localCenters[bodyIndex];
    m3DeriveMass(world, bodyIndex);
    m3Vec3 now = world->bodies.localCenters[bodyIndex];
    if (now.x == was.x && now.y == was.y && now.z == was.z)
    {
        return;
    }
    // Contacts are held from the center of mass.
    for (int32_t s = world->bodies.bodyShapeHead[bodyIndex]; s >= 0; s = world->shapes.shapeNext[s])
    {
        m3ForgetFullTests(world, s);
    }
}

// A point of a shape's frame in its body's frame.
static m3Vec3 InBodyFrame(const m3MassShape* shape, m3Vec3 p)
{
    return shape->hasOffset != 0 ? m3Add3(shape->localPos, m3RotateVec3(shape->localRot, p)) : p;
}

float m3HullReach(const m3MassShape* shape, m3Vec3 center)
{
    float reach2 = 0.0f;
    for (int32_t v = 0; shape->hull != NULL && v < shape->hull->vertexCount; ++v)
    {
        m3Vec3 d = m3Sub3(InBodyFrame(shape, shape->hull->vertices[v]), center);
        reach2 = m3MaxF(reach2, m3Dot3(d, d));
    }
    return sqrtf(reach2);
}

// The square root of the turn a unit impulse at point p of the body
// gives it (src/joint_lever.h). It is a seminorm of the arm, so a ball of
// radius r around p turns it by at most this plus r over the root of the
// smallest moment.
static double TurnRoot(const m3Mat3* invInertia, m3Vec3 center, m3Vec3 p)
{
    return sqrt(m3LeverTurn(invInertia, m3Sub3(p, center)));
}

// The largest root turn any point of shape gives a body of this inverse
// inertia, center and largest inverse moment.
static double ShapeTurnRoot(const m3MassShape* shape, const m3Mat3* invInertia, m3Vec3 center,
                            double largestInverse)
{
    const m3ShapeGeom* g = &shape->geom;
    double radius = sqrt(largestInverse) * (double)g->s;
    if (shape->type == (uint8_t)m3_sphereShape)
    {
        return TurnRoot(invInertia, center, InBodyFrame(shape, g->v)) + radius;
    }
    if (shape->type == (uint8_t)m3_capsuleShape)
    {
        return fmax(TurnRoot(invInertia, center, InBodyFrame(shape, g->v)),
                    TurnRoot(invInertia, center, InBodyFrame(shape, g->v2))) +
               radius;
    }
    double root = 0.0;
    if (shape->type == (uint8_t)m3_hullShape && shape->hull != NULL)
    {
        for (int32_t v = 0; v < shape->hull->vertexCount; ++v)
        {
            root = fmax(root,
                        TurnRoot(invInertia, center, InBodyFrame(shape, shape->hull->vertices[v])));
        }
    }
    return root;
}

bool m3ContactLeverFits(m3MassShapeRead read, const void* context, int32_t head,
                        const m3LeverBody* body, const m3Mat3* inertia, bool massive)
{
    if (!massive)
    {
        return true;
    }
    m3Vec3 moments;
    m3Quat frame;
    m3PrincipalAxes(inertia, &moments, &frame);
    double largestInverse =
        1.0 / fmin((double)moments.x, fmin((double)moments.y, (double)moments.z));
    double root = 0.0;
    m3MassShape shape;
    for (int32_t s = head; s != -1; s = shape.next)
    {
        read(context, s, &shape);
        if (shape.collides != 0)
        {
            root =
                fmax(root, ShapeTurnRoot(&shape, &body->invInertia, body->center, largestInverse));
        }
    }
    // The turn over the inverse mass: mass times the squared arm over the
    // moment it turns, along the arm's own directions.
    return root * root <= M3_CONTACT_LEVER_LIMIT * (double)body->invMass; // false for NaN
}

// Whether body, taking this type and change, keeps every joint on it
// within its lever ratio and itself within its contact lever ratio.
M3_NODISCARD static bool LeversFit(const m3World* world, int32_t body, uint8_t type,
                                   const ShapeChange* change)
{
    m3Mat3 inertia;
    bool massive;
    m3LeverBody next = MassWith(world, body, type, change, &inertia, &massive);
    WorldShapes shapes = {world, change};
    return m3BodyJointsFit(world, body, &next) &&
           (type != (uint8_t)m3_dynamicBody ||
            m3ContactLeverFits(ReadWorldShape, &shapes, world->bodies.bodyShapeHead[body], &next,
                               &inertia, massive));
}

bool m3ShapeRemovalFits(const m3World* world, int32_t slot)
{
    int32_t body = world->shapes.shapeBody[slot];
    ShapeChange change = {slot, true, 0, NULL, 0.0f, false, false};
    return LeversFit(world, body, world->bodies.types[body], &change);
}

bool m3BodyTypeFits(const m3World* world, int32_t body, uint8_t type)
{
    return LeversFit(world, body, type, NULL);
}

bool m3ShapeFilterFits(const m3World* world, int32_t slot, bool collides)
{
    int32_t body = world->shapes.shapeBody[slot];
    ShapeChange change = {slot, false, 0, NULL, 0.0f, true, collides};
    return LeversFit(world, body, world->bodies.types[body], &change);
}
