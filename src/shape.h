// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shapes: internal declarations.

#ifndef MAUL3D_SRC_SHAPE_H
#define MAUL3D_SRC_SHAPE_H

#include "joint_lever.h"
#include "world_internal.h"

void m3EnableShapeHitEventsInternal(m3World* world, int32_t slot, int32_t on);

void m3EnableShapePreSolveInternal(m3World* world, int32_t slot, int32_t on);

void m3SetShapeFrictionInternal(m3World* world, int32_t slot, float value);

void m3SetShapeRestitutionInternal(m3World* world, int32_t slot, float value);

void m3SetShapeRollingInternal(m3World* world, int32_t slot, float value);

void m3SetShapeDensityInternal(m3World* world, int32_t slot, float value);

// The argument side of a geometry swap: a sphere or capsule shape not a
// character's, taking a sphere or capsule the create would take.
m3Result m3ShapeSwapCheck(const m3World* world, int32_t slot, uint8_t type,
                          const m3ShapeGeom* geom);
M3_NODISCARD bool m3SetShapeGeomInternal(m3World* world, int32_t slot, uint8_t type,
                                         const m3ShapeGeom* geom);

// The material wall: count 1..8, finite entries, nonnegative frictions,
// restitutions and resistances, every triangle byte < count. Set, replay
// and restore all check paint through it.
M3_NODISCARD bool m3MeshMaterialsValid(const m3MeshSurfaceMaterial* materials,
                                       int32_t materialCount, const uint8_t* triangleMaterials,
                                       int32_t triangleCount);

// Applies paint that passes the wall (replay hands it raw bytes).
M3_NODISCARD bool m3SetMeshMaterialsInternal(m3World* world, int32_t meshIndex,
                                             const m3MeshSurfaceMaterial* materials,
                                             int32_t materialCount,
                                             const uint8_t* triangleMaterials);

// Content a shape create hands over, built before the create: a hull
// from QuickHull, or staged mesh, voxel or height field content. All NULL
// for the plain geometry kinds.
typedef struct m3ShapeContent
{
    const m3HullData* hull;
    const m3MeshData* mesh;
    const m3VoxelChunkData* voxels;
    const m3HeightFieldData* heightField;
} m3ShapeContent;

// Materials and the compound pose of a def, the geometry a create leaves
// in a slot of each type, and the geometry of the plain shape kinds. The
// internal create checks them; public doors check them first to refuse
// bad input as invalid or past a bound rather than as capacity, and restore checks every
// slot's geometry with m3ShapeGeomCheck.
m3Result m3ShapeDefCheck(const m3ShapeDef* def);
m3Result m3ShapeGeomCheck(uint8_t type, const m3ShapeGeom* geom);
m3Result m3PlainGeomCheck(uint8_t type, const m3ShapeGeom* geom);
// A capsule whose points meet is a sphere: every create of a shape and
// the setter refuse one. Only a character's own capsule, which create and
// the stance build, may have zero height.
M3_NODISCARD bool m3CapsuleHasLength(const m3ShapeGeom* geom);

int32_t m3CreateShapeInternal(m3World* world, int32_t bodyIndex, uint8_t type,
                              const m3ShapeGeom* geom, const m3ShapeDef* def,
                              const m3ShapeContent* content);

// wake false leaves what lay on it asleep.
void m3DestroyShapeInternal(m3World* world, int32_t index, bool wake);

// Rebuilds the list of live plane shapes (world->shapes.planeShapes).
void m3RebuildPlaneList(m3World* world);

// A shape as the mass computation reads it, from a world or from bytes a
// restore checks: its type, geometry, density, hull (NULL for none),
// offset and whether it can collide, and the next shape on its body (-1
// for none).
typedef struct m3MassShape
{
    uint8_t type;
    uint8_t hasOffset;
    uint8_t collides;
    m3ShapeGeom geom;
    float density;
    const m3HullData* hull;
    m3Vec3 localPos;
    m3Quat localRot;
    int32_t next;
} m3MassShape;

typedef void (*m3MassShapeRead)(const void* context, int32_t shape, m3MassShape* out);

// Whether a shape with this sensor flag and filter can ever touch another
// shape through a contact: a sensor never does, and otherwise a shared
// positive group, or a category and a mask that are both nonzero, lets
// the pair filter pass it.
M3_NODISCARD static inline bool m3ShapeCanCollide(uint8_t sensor, uint64_t categoryBits,
                                                  uint64_t maskBits, int32_t groupIndex)
{
    return sensor == 0 && (groupIndex > 0 || (categoryBits != 0 && maskBits != 0));
}

// Whether a shape of this type is static geometry, which lives only on a
// static body: create, the type change and restore each hold to it.
M3_NODISCARD static inline bool m3ShapeIsStaticOnly(uint8_t type)
{
    return type == (uint8_t)m3_planeShape || type == (uint8_t)m3_meshShape ||
           type == (uint8_t)m3_heightFieldShape || type == (uint8_t)m3_voxelChunkShape;
}

// Whether a dynamic body of this mass and inertia keeps M3_CONTACT_LEVER_LIMIT
// over the shapes listed from head: its mass times the squared arm of any
// point of a shape that can collide, over the moment that arm turns it,
// bounded from above at each vertex, sphere and capsule end. A body whose
// shapes bear no mass keeps it.
M3_NODISCARD bool m3ContactLeverFits(m3MassShapeRead read, const void* context, int32_t head,
                                     const m3LeverBody* body, const m3Mat3* inertia, bool massive);

// The mass a dynamic body takes from the shapes listed from head, as the
// step reads it, its inertia about the center, and whether its shapes bear
// any (unit mass and no inertia when they bear none). Every mass the world
// holds comes from it, and restore asks it of the bytes it checks.
m3LeverBody m3DynamicMassOf(m3MassShapeRead read, const void* context, int32_t head,
                            m3Mat3* inertiaOut, bool* massiveOut);

void m3RecomputeMass(m3World* world, int32_t bodyIndex);

// The same for a body whose shapes and center did not change, but whose mass
// is not known yet: a restore's, whose contacts belong to the center that is
// computed here, so it forgets none.
void m3DeriveMass(m3World* world, int32_t bodyIndex);

// How far a hull shape's farthest corner is from its body's center of mass;
// zero for any other shape.
float m3HullReach(const m3MassShape* shape, m3Vec3 center);

// How a shape's mass fits its body. Its own floors are a property of the
// geometry and density it is given, so a call passing them is the
// caller's bug; the body's total and its joints' lever ratios also
// depend on the world's other shapes and joints, which a correct program
// can meet.
typedef enum m3MassFit
{
    m3_massFits,
    m3_massBelowFloor,
    m3_massPastWorld,
} m3MassFit;

// Whether shape slot's body, if dynamic, would keep every mass-bearing
// shape at M3_MIN_MASS and M3_MIN_INERTIA or more and its total mass
// within M3_MASS_LIMIT, every joint on it within its lever ratio
// (src/joint_lever.h) and the body within its contact lever ratio, with
// slot given this type, geometry and density
// (src/shape_mass.c). Create, reshape and density changes ask it first;
// only a dynamic body's mass reaches the solver.
m3MassFit m3ShapeMassFit(const m3World* world, int32_t slot, uint8_t type, const m3ShapeGeom* geom,
                         float density);
M3_NODISCARD bool m3ShapeMassFits(const m3World* world, int32_t slot, uint8_t type,
                                  const m3ShapeGeom* geom, float density);

// The same bounds over body's shapes as they stand, asked when a body
// turns dynamic.
M3_NODISCARD bool m3BodyMassFits(const m3World* world, int32_t body);

// Whether every joint on shape slot's body keeps its lever ratio
// (src/joint_lever.h), and the body its contact lever ratio, once slot
// leaves the body. Destroy asks it first.
M3_NODISCARD bool m3ShapeRemovalFits(const m3World* world, int32_t slot);

// Whether every joint on body keeps its lever ratio, and the body its
// contact lever ratio, once the body takes this type and the mass the type
// gives it. A type change asks it first.
M3_NODISCARD bool m3BodyTypeFits(const m3World* world, int32_t body, uint8_t type);

// Whether shape slot's body keeps its contact lever ratio once slot can
// collide or not as collides says. A filter change asks it first.
M3_NODISCARD bool m3ShapeFilterFits(const m3World* world, int32_t slot, bool collides);

// Whether one shape of this type, geometry, density and hull content (NULL
// for a shape with none) bears no mass or weighs at least M3_MIN_MASS
// with every principal moment at least M3_MIN_INERTIA; adds its mass to
// *total. The checks above and restore's ask it.
M3_NODISCARD bool m3ShapeMassFloors(uint8_t type, const m3ShapeGeom* geom, const m3HullData* hull,
                                    float density, double* total);

// A material scalar a shape setter or replay may write: friction and
// rolling resistance non-negative, restitution within M3_RATIO_LIMIT
// (op is the setter's journal op).
m3Result m3ShapeScalarCheck(int32_t op, float value);
m3Result m3SurfaceVelocityCheck(m3Vec3 velocity);

void m3SetSurfaceVelocityInternal(m3World* world, int32_t slot, m3Vec3 v);
// Whether shape slot may take this filter: one under which it starts to
// collide must keep its body's contact lever ratio. The setter and replay
// ask it first.
M3_NODISCARD bool m3ShapeFilterKeepsLevers(const m3World* world, int32_t slot,
                                           uint64_t categoryBits, uint64_t maskBits,
                                           int32_t groupIndex);
void m3SetFilterInternal(m3World* world, int32_t slot, uint64_t categoryBits, uint64_t maskBits,
                         int32_t groupIndex);

#endif // MAUL3D_SRC_SHAPE_H
