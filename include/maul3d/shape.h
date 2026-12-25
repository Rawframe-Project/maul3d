// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shapes: geometry, materials, filters, compounds, meshes,
// heightfields and voxel chunks.

#ifndef MAUL3D_SHAPE_H
#define MAUL3D_SHAPE_H

#include "maul3d/body.h"

#ifdef __cplusplus
extern "C"
{
#endif

    typedef int32_t m3ShapeType;
    enum
    {
        m3_sphereShape = 0,
        m3_planeShape = 1,       // static bodies only: an infinite half-space
        m3_hullShape = 2,        // convex hull: boxes and point clouds
        m3_capsuleShape = 3,     // a segment with a radius
        m3_meshShape = 4,        // static triangle soup
        m3_voxelChunkShape = 5,  // dense 16^3 voxel chunk
        m3_heightFieldShape = 6, // native grid terrain
    };

    typedef struct m3Sphere
    {
        m3Vec3 center; // body frame, within 1e4 m
        float radius;  // positive, at most 1e4 m
    } m3Sphere;

    /// Half-space: points p with dot(normal, p) <= offset are solid,
    /// p in the body's frame as for every shape, so the plane moves with
    /// its body's pose and the shape's local transform.
    /// A native plane, instead of a huge box or a height field.
    typedef struct m3Plane
    {
        m3Vec3 normal; // normalized on create
        float offset;
    } m3Plane;

    /// A slice of space for m3Shape_GetSubmergedPart: the points p with
    /// low <= dot(axis, p - origin) <= high.
    typedef struct m3Slab
    {
        m3Pos3 origin; // world, within M3_POSITION_LIMIT
        m3Vec3 axis;   // world, any length but zero; used at unit length
        float low;     // meters along the axis, at most high
        float high;
    } m3Slab;

    /// The part of a shape below a surface, from m3Shape_GetSubmergedPart.
    typedef struct m3SubmergedPart
    {
        m3Pos3 center;     // world: of the part below, of the whole when dry
        float volume;      // of the part below, cubic meters; 0 when dry
        float wholeVolume; // of the shape, or of its slice in the slab
        float area;        // the surface cuts out of it, square meters
    } m3SubmergedPart;

    typedef struct m3ShapeDef
    {
        /// kg/m^3, positive and at most 1e6. On a dynamic body every
        /// shape that carries mass weighs at least 1e-6 kg with every
        /// principal moment at least 1e-12 kg m^2, and the body at most
        /// 1e20 kg in all; a create past them is refused.
        float density;
        float friction;    // finite, non-negative
        float restitution; // non-negative, at most 1e4
        /// Collision filtering. A pair collides when each
        /// side's category intersects the other's mask, unless a
        /// shared nonzero groupIndex overrides: positive forces
        /// collision, negative forbids it.
        /// Defaults: category 1, mask all bits, group 0.
        M3_ALIGN8 uint64_t categoryBits;
        M3_ALIGN8 uint64_t maskBits;
        int32_t groupIndex;

        /// Rolling resistance: a dimensionless material knob
        /// braking relative rotation at contacts, mixed by maximum
        /// across the pair and scaled by the pair's extent. Zero (the default) rolls free; around
        /// 0.01 to 0.1 reads as soft ground. Without it a sphere
        /// pile literally never stops rolling or sleeping.
        float rollingResistance;

        /// Conveyor velocity of the surface, world frame: contacts
        /// drive the tangential speed toward it. Zero by default;
        /// within 1e5 m/s on every axis.
        m3Vec3 surfaceVelocity;
        M3_ALIGN8 uint64_t userData;

        /// A sensor detects overlap and fires its own begin and end
        /// events but never produces contact response: bodies pass
        /// through, bullets do not stop, sleepers are not woken.
        /// Sensors do not sense other sensors.
        bool isSensor;
        bool enableHitEvents;      // default false: streams cost
        bool enablePreSolveEvents; // default false: veto calls cost
        /// Compound offset: the shape's transform relative to
        /// its body. Identity by default; a near-unit rotation is
        /// demanded and stored at unit length, and each offset
        /// component stays within 1e4 m; garbage refuses at create.
        m3Vec3 localPosition;
        m3Quat localRotation;
        int32_t internalValue;
    } m3ShapeDef;

    /// Returns a def with pinned defaults (density 1, friction 0.6,
    /// restitution 0) and a valid cookie.
    ///
    /// @return The def, with the cookie the creates check.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3ShapeDef m3DefaultShapeDef(void);

    /// Create a sphere on a body and recompute the body's mass from
    /// its shapes (sphere mass = density * 4/3 pi r^3, inertia
    /// 0.4 m r^2). Every shape create leaves *shapeOut the null id on
    /// any failure, and changes nothing else. A shape created on a
    /// static body wakes every sleeping body it overlaps, and a plane
    /// every sleeping body; one created on a sleeping body leaves it
    /// asleep. Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param sphere    The sphere, in the shape's frame.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, a null sphere, a NaN center, or a radius that is
    ///         not positive or is NaN; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, or a center component or radius past
    ///         M3_LOCAL_LIMIT, infinities included, or a shape below the mass
    ///         floors of a dynamic body; m3_errorLimit, counting no misuse, for
    ///         a body mass the shape would carry past M3_MASS_LIMIT or a joint
    ///         on the body it would carry past its lever ratio;
    ///         m3_errorCapacity, counting no misuse, for a full shape pool or
    ///         an allocator that refuses the shape's broadphase entry;
    ///         m3_errorStale for a stale body; m3_errorBusy from host code the
    ///         world is running. Every refusal counts one misuse but those
    ///         marked as counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateSphereShape(m3World* world, m3BodyId body,
                                                     const m3ShapeDef* def, const m3Sphere* sphere,
                                                     m3ShapeId* shapeOut);

    /// Create a half-space on a STATIC body (a plane on a dynamic body
    /// returns m3_errorInvalid). The normal is normalized on create, and
    /// the offset is within M3_POSITION_LIMIT like every position: a
    /// farther plane returns m3_errorLimit.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param plane     The half-space, in the body's frame.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, a null plane, a normal that is not finite or is
    ///         near zero, a NaN offset, or a body that is not static;
    ///         m3_errorLimit for a def localPosition component past
    ///         M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT, a restitution
    ///         past M3_RATIO_LIMIT, a surfaceVelocity component past
    ///         M3_SPEED_LIMIT, or an offset past M3_POSITION_LIMIT, infinities
    ///         included; m3_errorCapacity, counting no misuse, for a full shape
    ///         pool; m3_errorStale for a stale body; m3_errorBusy from host
    ///         code the world is running. Every refusal counts one misuse but
    ///         those marked as counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreatePlaneShape(m3World* world, m3BodyId body,
                                                    const m3ShapeDef* def, const m3Plane* plane,
                                                    m3ShapeId* shapeOut);

    /// Create a box (a convex hull with analytic mass properties:
    /// m = 8 rho hx hy hz, I = m/3 diag(hy^2+hz^2, ...) about the
    /// center). Half extents are positive and at most 1e4. A box is a hull: it collides,
    /// casts and sweeps as one.
    /// Journaled.
    ///
    /// @param world        The world.
    /// @param body         The body the shape joins.
    /// @param def          The def, from m3DefaultShapeDef.
    /// @param halfExtents  The half extents, each positive and at most 1e4 m.
    /// @param shapeOut     Receives the new id; any failure leaves the null id
    ///                     there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, or a half extent that is not positive or is NaN;
    ///         m3_errorLimit for a def localPosition component past
    ///         M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT, a restitution
    ///         past M3_RATIO_LIMIT, a surfaceVelocity component past
    ///         M3_SPEED_LIMIT, or a half extent past M3_LOCAL_LIMIT, infinities
    ///         included, or a shape below the mass floors of a dynamic body;
    ///         m3_errorLimit, counting no misuse, for a body mass the shape
    ///         would carry past M3_MASS_LIMIT or a joint on the body it would
    ///         carry past its lever ratio; m3_errorCapacity, counting no
    ///         misuse, for a full shape or hull pool, or an allocator that
    ///         refuses the hull or the shape's broadphase entry; m3_errorStale
    ///         for a stale body; m3_errorBusy from host code the world is
    ///         running. Every refusal counts one misuse but those marked as
    ///         counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateBoxShape(m3World* world, m3BodyId body,
                                                  const m3ShapeDef* def, m3Vec3 halfExtents,
                                                  m3ShapeId* shapeOut);

    /// A capsule: the segment p1-p2 swept by a radius. Mass is the
    /// closed-form cylinder plus two hemispheres about the midpoint.
    typedef struct m3Capsule
    {
        m3Vec3 point1; // body frame, within 1e4 m
        m3Vec3 point2; // body frame, within 1e4 m
        float radius;  // positive, at most 1e4 m
    } m3Capsule;

    /// A capsule: the segment point1..point2 inflated by radius. A
    /// zero-length segment is refused (that shape is a sphere; use
    /// m3CreateSphereShape).
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param capsule   The capsule, in the shape's frame.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, a null capsule, a NaN point, a radius that is not
    ///         positive or is NaN, or a zero-length segment; m3_errorLimit for
    ///         a def localPosition component past M3_LOCAL_LIMIT, a density
    ///         past M3_DENSITY_LIMIT, a restitution past M3_RATIO_LIMIT, a
    ///         surfaceVelocity component past M3_SPEED_LIMIT, or a point
    ///         component or radius past M3_LOCAL_LIMIT, infinities included, or
    ///         a shape below the mass floors of a dynamic body; m3_errorLimit,
    ///         counting no misuse, for a body mass the shape would carry past
    ///         M3_MASS_LIMIT or a joint on the body it would carry past its
    ///         lever ratio; m3_errorCapacity, counting no misuse, for a full
    ///         shape pool or an allocator that refuses the shape's broadphase
    ///         entry; m3_errorStale for a stale body; m3_errorBusy from host
    ///         code the world is running. Every refusal counts one misuse but
    ///         those marked as counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateCapsuleShape(m3World* world, m3BodyId body,
                                                      const m3ShapeDef* def,
                                                      const m3Capsule* capsule,
                                                      m3ShapeId* shapeOut);

    /// A faceted cylinder: the factory builds a
    /// 2N-vertex prism through the interned hull path (N = segments,
    /// clamped to [3, 32] so 2N fits the 64-vertex hull), so mass,
    /// contacts, casts, carving, and CCD all inherit exact hull math
    /// for the prism. The documented trade: the side is an N-gon,
    /// not a curve; 24 segments roll visually smooth at meter
    /// scales. Degenerate axes and radii are refused like every
    /// hull.
    typedef struct m3Cylinder
    {
        m3Vec3 point1; // center of one cap
        m3Vec3 point2; // center of the other
        float radius;
    } m3Cylinder;

    /// Create a faceted cylinder: a prism of 2 * segments vertices,
    /// built and refused by m3CreateHullShape, so its mass, contacts
    /// and casts are the prism's exactly. The side is a segments-gon,
    /// not a curve; 24 segments roll visually smooth at meter scales.
    /// Segments clamp to [3, 32] and are never refused.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param cylinder  The cylinder, in the shape's frame.
    /// @param segments  The side's facet count, clamped to [3, 32].
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, a null cylinder, a NaN cap point, a radius that is
    ///         not positive or is NaN, a zero-length axis, or a prism the hull
    ///         builder finds degenerate; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, a cap point component or radius past
    ///         M3_LOCAL_LIMIT, or a prism vertex past it, infinities included,
    ///         or a shape below the mass floors of a dynamic body;
    ///         m3_errorLimit, counting no misuse, for a body mass the shape
    ///         would carry past M3_MASS_LIMIT or a joint on the body it would
    ///         carry past its lever ratio; m3_errorCapacity, counting no
    ///         misuse, for a full shape or hull pool, or an allocator that
    ///         refuses the hull builder's memory, the hull or the shape's
    ///         broadphase entry; m3_errorStale for a stale body; m3_errorBusy
    ///         from host code the world is running. Every refusal counts one
    ///         misuse but those marked as counting none and any with a null
    ///         world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateCylinderShape(m3World* world, m3BodyId body,
                                                       const m3ShapeDef* def,
                                                       const m3Cylinder* cylinder, int32_t segments,
                                                       m3ShapeId* shapeOut);

    /// Runtime geometry replacement: swap a sphere or capsule
    /// shape's geometry in place; conversions between the two are
    /// legal. Hulls, meshes, voxels, and planes refuse loudly
    /// (interned slabs are immutable by law). Journaled; mass,
    /// extents, and the broadphase follow, and sleepers around both
    /// the old and the new bounds wake. The new geometry takes the
    /// create's bounds. Returns m3_success; m3_errorLimit when the
    /// body's total mass would pass M3_MASS_LIMIT or a joint on it its
    /// lever ratio, which changes nothing and counts no misuse;
    /// m3_errorStale for a stale id, m3_errorInvalid for the null id, a
    /// shape of another kind, a character's capsule or bad geometry,
    /// m3_errorLimit for geometry past a bound or a shape below the mass
    /// floors, and m3_errorBusy inside a step callback, which change
    /// nothing and count one misuse.
    ///
    /// @param world   The world.
    /// @param shape   The shape.
    /// @param sphere  The new sphere; null is refused as invalid.
    /// @return m3_success, or one of the refusals above.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3Shape_SetSphere(m3World* world, m3ShapeId shape,
                                                   const m3Sphere* sphere);

    /// Replaces a sphere or capsule shape's geometry with a capsule, as
    /// m3Shape_SetSphere does with a sphere.
    ///
    /// @param world    The world.
    /// @param shape    The shape.
    /// @param capsule  The new capsule; null is refused as invalid.
    /// @return m3_success, or a refusal as m3Shape_SetSphere lists.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3Shape_SetCapsule(m3World* world, m3ShapeId shape,
                                                    const m3Capsule* capsule);

    /// A convex hull built from a point cloud (QuickHull, coplanar
    /// faces merged, mass integrated). Between 4 and M3_MAX_HULL_POINTS
    /// points, each coordinate within M3_LOCAL_LIMIT of the body origin. A point within 512
    /// times the builder's tolerance (16 FLT_EPSILON of the cloud's
    /// summed extents) of an earlier point is merged into it, so the
    /// hull may lose detail up to about 1e-3 of the summed extents.
    /// Degenerate clouds (coplanar, collinear, or fewer than four
    /// points once merged) return m3_errorInvalid, and a cloud of more
    /// than M3_MAX_HULL_POINTS points m3_errorLimit. An allocator that
    /// refuses the builder's working memory returns m3_errorCapacity,
    /// with the world as it was. A hull keeps at most 64 vertices; the
    /// builder stops adding points there.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param points    The cloud, in the shape's frame.
    /// @param count     The number of points, 4 to M3_MAX_HULL_POINTS.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, null points, a count of 0 or less, a NaN point, or
    ///         a degenerate cloud: coplanar, collinear, or fewer than four
    ///         points once merged; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, a count past M3_MAX_HULL_POINTS, or a point
    ///         component past M3_LOCAL_LIMIT, infinities included, or a shape
    ///         below the mass floors of a dynamic body; m3_errorLimit, counting
    ///         no misuse, for a body mass the shape would carry past
    ///         M3_MASS_LIMIT or a joint on the body it would carry past its
    ///         lever ratio; m3_errorCapacity, counting no misuse, for a full
    ///         shape or hull pool, or an allocator that refuses the builder's
    ///         memory, the hull or the shape's broadphase entry; m3_errorStale
    ///         for a stale body; m3_errorBusy from host code the world is
    ///         running. Every refusal counts one misuse but those marked as
    ///         counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateHullShape(m3World* world, m3BodyId body,
                                                   const m3ShapeDef* def, const m3Vec3* points,
                                                   int32_t count, m3ShapeId* shapeOut);

    /// A static triangle mesh (level geometry, voxel chunk surfaces).
    /// Static bodies only; up to M3_MAX_MESH_VERTICES vertices and
    /// M3_MAX_MESH_TRIANGLES triangles per mesh, three indices each,
    /// counter-clockwise from outside: contacts cull the back side.
    /// Every vertex lies within M3_GEOMETRY_LIMIT of the body origin.
    /// Ghost collisions on shared edges are filtered by feature welding.
    /// A dynamic body, an index past the vertices or a NaN vertex returns
    /// m3_errorInvalid; a count or a vertex past its bound m3_errorLimit.
    /// Journaled.
    ///
    /// @param world          The world.
    /// @param body           The body the shape joins.
    /// @param def            The def, from m3DefaultShapeDef.
    /// @param vertices       The vertices, in the shape's frame.
    /// @param vertexCount    The number of vertices, 3 to M3_MAX_MESH_VERTICES.
    /// @param indices        Three vertex indices per triangle.
    /// @param triangleCount  The number of triangles, 1 to
    ///                       M3_MAX_MESH_TRIANGLES.
    /// @param shapeOut       Receives the new id; any failure leaves the null
    ///                       id there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, null vertices or indices, fewer than 3 vertices or
    ///         1 triangle, an index past the vertices, a NaN vertex, or a body
    ///         that is not static; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, a vertex count past M3_MAX_MESH_VERTICES, a
    ///         triangle count past M3_MAX_MESH_TRIANGLES, or a vertex component
    ///         past M3_GEOMETRY_LIMIT, infinities included; m3_errorCapacity,
    ///         counting no misuse, for a full shape or mesh pool, or an
    ///         allocator that refuses the mesh, its build memory or the shape's
    ///         broadphase entry; m3_errorStale for a stale body; m3_errorBusy
    ///         from host code the world is running. Every refusal counts one
    ///         misuse but those marked as counting none and any with a null
    ///         world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateMeshShape(m3World* world, m3BodyId body,
                                                   const m3ShapeDef* def, const m3Vec3* vertices,
                                                   int32_t vertexCount, const uint16_t* indices,
                                                   int32_t triangleCount, m3ShapeId* shapeOut);

    /// A per-triangle surface material for mesh shapes: the
    /// struck triangle's entry replaces the SHAPE's friction,
    /// restitution, and rolling resistance in the contact mix, and
    /// its surface velocity feeds the conveyor row (a moving
    /// walkway per triangle). All finite, frictions and resistances
    /// nonnegative.
    typedef struct m3MeshSurfaceMaterial
    {
        float friction;
        float restitution;
        float rollingResistance;
        m3Vec3 surfaceVelocity; // world frame, the conveyor tangent
    } m3MeshSurfaceMaterial;

    /// Paint material groups onto a mesh shape: up to 8 entries and
    /// one group index byte per triangle (triangleMaterials, length
    /// = the mesh's triangle count, every byte < materialCount).
    /// Journaled; refuses loudly on a non-mesh shape, hostile
    /// values, or out-of-range group bytes. A mesh without painted
    /// materials keeps using its shape material everywhere.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world              The world.
    /// @param shape              The shape.
    /// @param materials          The materials, materialCount of them.
    /// @param materialCount      The number of materials, 1 to
    ///                           M3_MAX_MESH_MATERIALS.
    /// @param triangleMaterials  One material index per triangle.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3MeshShape_SetMaterials(m3World* world, m3ShapeId shape,
                                         const m3MeshSurfaceMaterial* materials,
                                         int32_t materialCount, const uint8_t* triangleMaterials);

    /// Paint a height field shape: up to 8 material entries and one byte
    /// per cell (cellMaterials, (nx - 1) * (nz - 1) of them, x fastest),
    /// each a group below materialCount or M3_HEIGHTFIELD_HOLE. A group's
    /// material replaces the shape's in a contact on that cell, and a cast
    /// hit reports it; with no materials (materialCount 0) every byte is 0
    /// or a hole. A hole's two triangles are gone: no contact, cast,
    /// overlap, sweep or draw meets them, so a cave entrance can open in
    /// the terrain. A height field starts unpainted, its cells all group 0
    /// with no materials. Every sleeping body the shape overlaps wakes.
    /// Journaled.
    /// A stale or null id, a shape that is not a height field, null cells,
    /// null materials with a count above 0, a count past 8, a material
    /// whose friction, restitution or rolling resistance is negative or not
    /// finite or whose surface velocity is not finite, a cell byte past the
    /// count that is not a hole, or a call from host code the world is
    /// running changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world          The world.
    /// @param shape          The height field shape.
    /// @param materials      The materials, materialCount of them; may be
    ///                       null when materialCount is 0.
    /// @param materialCount  The number of materials, 0 to
    ///                       M3_MAX_MESH_MATERIALS.
    /// @param cellMaterials  One group or M3_HEIGHTFIELD_HOLE per cell.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3HeightFieldShape_SetMaterials(m3World* world, m3ShapeId shape,
                                                const m3MeshSurfaceMaterial* materials,
                                                int32_t materialCount,
                                                const uint8_t* cellMaterials);

    /// A heightfield chunk: an nx by nz grid of heights (row-major,
    /// x fastest) spaced `cellSize` apart in x and z, triangulated
    /// into a static mesh through the same welded triangle path.
    /// Grid limits per chunk: 2 to M3_MAX_HEIGHTFIELD_MESH_SIZE in each
    /// direction; larger terrain tiles as chunks, the voxel-world model.
    /// The cell size is positive and within M3_CELL_LIMIT, and every
    /// height within M3_GEOMETRY_LIMIT; past either is m3_errorLimit.
    /// The grid's minimum corner sits at the body origin.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param heights   nx * nz heights, row-major with x fastest.
    /// @param nx        The samples along x, 2 to M3_MAX_HEIGHTFIELD_MESH_SIZE.
    /// @param nz        The samples along z, 2 to M3_MAX_HEIGHTFIELD_MESH_SIZE.
    /// @param cellSize  The spacing, meters, positive and within M3_CELL_LIMIT.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, null heights, fewer than 2 samples along an axis, a
    ///         cell size that is not positive or is NaN, a NaN height, or a
    ///         body that is not static; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, a sample count past
    ///         M3_MAX_HEIGHTFIELD_MESH_SIZE along an axis, a cell size past
    ///         M3_CELL_LIMIT, or a height past M3_GEOMETRY_LIMIT, infinities
    ///         included; m3_errorCapacity, counting no misuse, for a full shape
    ///         or mesh pool, or an allocator that refuses the grid's staging,
    ///         the mesh, its build memory or the shape's broadphase entry;
    ///         m3_errorStale for a stale body; m3_errorBusy from host code the
    ///         world is running. Every refusal counts one misuse but those
    ///         marked as counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateHeightFieldMeshShape(m3World* world, m3BodyId body,
                                                              const m3ShapeDef* def,
                                                              const float* heights, int32_t nx,
                                                              int32_t nz, float cellSize,
                                                              m3ShapeId* shapeOut);

    /// The NATIVE grid heightfield: the same nx-by-nz grid
    /// contract as above, but stored as raw heights (four bytes per
    /// sample) instead of triangulated into a mesh: the low-memory
    /// terrain path. Grid limits per chunk: 2 to
    /// M3_MAX_HEIGHTFIELD_SIZE in each direction; larger terrain tiles
    /// as chunks. The cell size and the heights are bounded as above.
    /// Static bodies only; the minimum corner sits at the shape's origin,
    /// which def's localPosition and localRotation place on the body, so
    /// one body can carry a terrain's chunks and a body can turn them.
    /// Rays, contacts, overlaps, shape casts, movers and continuous
    /// collision all see its triangles.
    ///
    /// Seams: the ground goes on from one height field into another across
    /// each border edge they share, where two neighboring border samples of
    /// one lie on two neighboring border samples of the other, each within
    /// 5 mm (a quarter of a cell for cells under 2 cm). So the two need the
    /// same cell size; on whatever bodies they are and however each is
    /// turned does not matter. A body crosses a flat seam without a bump,
    /// and a ridge along one stays a ridge. Both fields must collide with
    /// the body, and both be sensors or neither. A border no field goes on
    /// from stays a rim.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param heights   nx * nz heights, row-major with x fastest.
    /// @param nx        The samples along x, 2 to M3_MAX_HEIGHTFIELD_SIZE.
    /// @param nz        The samples along z, 2 to M3_MAX_HEIGHTFIELD_SIZE.
    /// @param cellSize  The spacing, meters, positive and within M3_CELL_LIMIT.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, null heights, a body that is not static, fewer than
    ///         2 samples along an axis, a cell size that is not positive or is
    ///         NaN, or a NaN height; m3_errorLimit for a def localPosition
    ///         component past M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT,
    ///         a restitution past M3_RATIO_LIMIT, a surfaceVelocity component
    ///         past M3_SPEED_LIMIT, a sample count past M3_MAX_HEIGHTFIELD_SIZE
    ///         along an axis, a cell size past M3_CELL_LIMIT, or a height past
    ///         M3_GEOMETRY_LIMIT, infinities included; m3_errorCapacity,
    ///         counting no misuse, for a full shape or height field pool, or an
    ///         allocator that refuses the samples or the shape's broadphase
    ///         entry; m3_errorStale for a stale body; m3_errorBusy from host
    ///         code the world is running. Every refusal counts one misuse but
    ///         those marked as counting none and any with a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateHeightFieldShape(m3World* world, m3BodyId body,
                                                          const m3ShapeDef* def,
                                                          const float* heights, int32_t nx,
                                                          int32_t nz, float cellSize,
                                                          m3ShapeId* shapeOut);

    /// A voxel chunk: a dense 16x16x16 grid anchored at the shape's
    /// origin on its body, cells of `cellSize` meters, positive and within
    /// M3_CELL_LIMIT. `voxels` is one byte per
    /// voxel (zero = empty), x fastest then y then z; `payload` is
    /// an optional uint16 per voxel (material, health, type),
    /// carried as state and hashed. Static bodies only; sensors
    /// refused (sensor volumes are convex by contract); an empty
    /// grid refused. Solid voxels are CLOSED volumes: point-inside
    /// answers true inside filled cells. Rays, contacts, shape
    /// casts, and continuous collision all see voxel chunks; fast
    /// bodies and bullets sweep the merged surface, so a
    /// one-voxel-thick wall stops a bullet, and a wall whose voxel
    /// was cleared last step is a REAL hole.
    ///
    /// Seam welding: chunks weld automatically when both carry the
    /// exact identity rotation in the world, cell sizes match, and
    /// their world positions, offsets on their bodies included,
    /// differ by exactly one chunk extent along one axis (grid-laid
    /// level geometry, on one body or on several). An offset is a
    /// float: on a shared body, cell sizes such as 1, 0.5 and 0.25 lay
    /// a grid exactly, and one such as 0.1 does not, so give each of
    /// those chunks a body of its own, at whole multiples of
    /// (double)(16 * cellSize). Welded borders are interior
    /// geometry and never produce contact features, so bodies roll
    /// and slide across chunk boundaries without seam impulses.
    /// Rotated or misaligned chunks still collide correctly; they
    /// just do not weld.
    /// Journaled.
    ///
    /// @param world     The world.
    /// @param body      The body the shape joins.
    /// @param def       The def, from m3DefaultShapeDef.
    /// @param voxels    4096 occupancy bytes, x fastest then y then z.
    /// @param payload   4096 payload values in the same order, or null for
    ///                  zeros.
    /// @param cellSize  The cell size, meters, positive and within
    ///                  M3_CELL_LIMIT.
    /// @param shapeOut  Receives the new id; any failure leaves the null id
    ///                  there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or shapeOut,
    ///         the null body id, a body a character owns, a def
    ///         m3DefaultShapeDef did not make, a def localRotation that is not
    ///         finite or whose squared length is outside [0.99, 1.01], a NaN in
    ///         the def's localPosition, restitution or surfaceVelocity, a
    ///         density that is not positive or is NaN, a friction or rolling
    ///         resistance that is negative or not finite, a negative
    ///         restitution, null voxels, a cell size that is not positive or is
    ///         NaN, a body that is not static, a sensor def, or an empty grid;
    ///         m3_errorLimit for a def localPosition component past
    ///         M3_LOCAL_LIMIT, a density past M3_DENSITY_LIMIT, a restitution
    ///         past M3_RATIO_LIMIT, a surfaceVelocity component past
    ///         M3_SPEED_LIMIT, or a cell size past M3_CELL_LIMIT, infinities
    ///         included; m3_errorCapacity, counting no misuse, for a full shape
    ///         or voxel pool, an allocator that refuses the chunk, its surface
    ///         or the shape's broadphase entry, or a grid whose surface passes
    ///         M3_MAX_VOXEL_SURFACE_BOXES; m3_errorStale for a stale body;
    ///         m3_errorBusy from host code the world is running. Every refusal
    ///         counts one misuse but those marked as counting none and any with
    ///         a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateVoxelChunkShape(m3World* world, m3BodyId body,
                                                         const m3ShapeDef* def,
                                                         const uint8_t* voxels,
                                                         const uint16_t* payload, float cellSize,
                                                         m3ShapeId* shapeOut);

    /// Voxel edits: deterministic state transitions, journaled
    /// and replayed like every other mutation, fully inside the
    /// rollback delta. The collision surface rebuilds as a pure
    /// function of the grid after any occupancy change (a
    /// payload-only set touches no geometry), and dynamic bodies
    /// whose bounds touch the edited region are woken (a floor
    /// vanishing under a sleeper is a disturbance). Coordinates are
    /// voxel indices in [0, 15]; out-of-range and inverted regions
    /// refuse loudly. A chunk edited down to empty stays a valid
    /// shape that collides with nothing (the natural end state of
    /// destruction).
    ///
    /// Each edit returns m3_success when it landed; m3_errorStale for a
    /// stale id, m3_errorInvalid for the null id, a non-voxel shape or
    /// a bad argument, and m3_errorBusy inside a step callback, each
    /// counting one misuse. A chunk's surface holds at most
    /// M3_MAX_VOXEL_SURFACE_BOXES merged boxes; the slot reserved that
    /// much when its first chunk was created, so no edit asks the
    /// allocator. An edit whose surface would pass the bound returns
    /// m3_errorLimit: it changes nothing, journals nothing and counts
    /// no misuse, only m3Counters.voxelEditsRefused; a carve
    /// m3World_Explode loses to the bound counts in voxelCarvesDropped
    /// instead. A create whose grid passes it is refused with
    /// m3_errorCapacity.
    ///
    /// The anchor convention: an island is anchored through the
    /// CHUNK's y = 0 base layer, not through world ground. Build
    /// structures at their chunk's base; a floating platform is a
    /// chunk whose BODY sits in the air with the platform at local
    /// y = 0. Voxels with no path to the base layer survive
    /// creation but fragment on the first clearing edit anywhere in
    /// the chunk (the sweep is chunk-wide by design).
    ///
    /// @param world    The world.
    /// @param shape    The shape.
    /// @param x        The voxel's x index, 0 to 15.
    /// @param y        The voxel's y index, 0 to 15.
    /// @param z        The voxel's z index, 0 to 15.
    /// @param payload  The value the voxel carries.
    /// @return m3_success, or one of the refusals above.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3VoxelChunkShape_SetVoxel(m3World* world, m3ShapeId shape,
                                                            int32_t x, int32_t y, int32_t z,
                                                            uint16_t payload);

    /// Clears one voxel; an edit as m3VoxelChunkShape_SetVoxel describes.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @param x      The voxel's x index, 0 to 15.
    /// @param y      The voxel's y index, 0 to 15.
    /// @param z      The voxel's z index, 0 to 15.
    /// @return m3_success, or a refusal as m3VoxelChunkShape_SetVoxel lists.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3VoxelChunkShape_ClearVoxel(m3World* world, m3ShapeId shape,
                                                              int32_t x, int32_t y, int32_t z);

    /// Clears the inclusive box [lo, hi] per axis and writes the
    /// number of voxels it cleared to *clearedOut (zero is legal). A
    /// busy refusal leaves *clearedOut as it was; any other failure
    /// zeroes it, and a NULL clearedOut is refused with m3_errorInvalid.
    ///
    /// @param world       The world.
    /// @param shape       The shape.
    /// @param lo          The box's lower voxel indices, each 0 to 15.
    /// @param hi          The box's upper voxel indices, each at least lo's.
    /// @param clearedOut  Receives how many voxels were cleared.
    /// @return m3_success, or a refusal as m3VoxelChunkShape_SetVoxel lists,
    ///         with m3_errorInvalid also for a null lo, hi or clearedOut.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3VoxelChunkShape_ClearBox(m3World* world, m3ShapeId shape,
                                                            const int32_t lo[3],
                                                            const int32_t hi[3],
                                                            int32_t* clearedOut);

    /// Fill fraction: 255 is a whole voxel, 1 a sliver. A
    /// mass and destruction property, never geometry: the voxel
    /// still collides as a full box, but its fragment mass scales
    /// by fill / 255. Refuses zero fill (that is a clear: use
    /// m3VoxelChunkShape_ClearVoxel) and empty voxels. Journaled state,
    /// hashed, inside the rollback delta like every edit.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @param x      The voxel's x index, 0 to 15.
    /// @param y      The voxel's y index, 0 to 15.
    /// @param z      The voxel's z index, 0 to 15.
    /// @param fill   The fill, 1 to 255.
    /// @return m3_success, or a refusal as m3VoxelChunkShape_SetVoxel lists.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3VoxelChunkShape_SetFill(m3World* world, m3ShapeId shape,
                                                           int32_t x, int32_t y, int32_t z,
                                                           uint8_t fill);

    /// True while the id names a live shape of this world; false for
    /// the null id and stale generations, without counting misuse.
    ///
    /// @param world  The world; null gives false.
    /// @param shape  The id.
    /// @return Whether the shape is alive.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3Shape_IsValid(const m3World* world, m3ShapeId shape);

    /// The owning body, so a mover can tell its own shape from the
    /// world's. Null id for stale shapes.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The body's id; the null id for a null world, and for a stale or
    ///         null id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3BodyId m3Shape_GetBody(const m3World* world, m3ShapeId shape);

    /// Returns the shape's kind.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The kind; m3_sphereShape for a null world, and for a stale or
    ///         null id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3ShapeType m3Shape_GetType(const m3World* world, m3ShapeId shape);

    /// Returns the host's value the def or m3Shape_SetUserData set.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The value; 0 for a null world, and for a stale or null id, which
    ///         counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API uint64_t m3Shape_GetUserData(const m3World* world, m3ShapeId shape);

    /// Sets the host's value, carried unchanged. Journaled.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world     The world.
    /// @param shape     The shape.
    /// @param userData  The value.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_SetUserData(m3World* world, m3ShapeId shape, uint64_t userData);

    /// Returns whether the shape is a sensor.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return Whether it is; false for a null world, and for a stale or null
    ///         id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3Shape_IsSensor(const m3World* world, m3ShapeId shape);

    /// Returns the shape's broadphase bounds, margin included.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The bounds; a box at the origin for a null world, and for a
    ///         stale or null id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3WorldAabb m3Shape_GetAabb(const m3World* world, m3ShapeId shape);

    /// How much of a sphere, a capsule, a box or another hull lies below a
    /// plane: the question behind buoyancy for water a game makes itself,
    /// with waves, currents and as many waters as it likes. It pushes
    /// nothing and keeps nothing; the game applies the forces. See
    /// docs/user/water.md.
    ///
    /// The part lies below the plane through `surface` that faces along
    /// `up`. A slab narrows the question to a slice of a box or a hull, so a
    /// long one can ask with a plane of its own for each stretch of a wave.
    /// Slices whose planes meet share nothing and leave nothing out: their
    /// volumes add up to the whole's.
    ///
    /// Boxes, hulls and spheres are exact to rounding, and a capsule to a
    /// ten-thousandth of its volume. The center is a point of the shape in
    /// every answer, so nothing has to be divided by a volume that may be 0:
    ///
    /// - Wholly below: volume is wholeVolume, area is 0, and center is the
    ///   middle of the whole.
    /// - Wholly above, or with less than a billionth of it below: volume and
    ///   area are 0, and center is the middle of the whole.
    /// - A slab beside the shape, or with less than a billionth of it: all
    ///   three are 0, and center is the middle of the shape.
    ///
    /// The whole is the shape's slice where a slab is given. Not journaled.
    ///
    /// @param world    The world.
    /// @param shape    A sphere, a capsule, a box or another hull.
    /// @param surface  A point of the plane, in world space, within
    ///                 M3_POSITION_LIMIT.
    /// @param up       The direction the plane faces, of any length but zero.
    /// @param slab     The slice asked for, or null for the whole shape.
    /// @param partOut  Receives the answer; zero on any refusal.
    /// @return m3_success; m3_errorInvalid for a null world or partOut, the
    ///         null id, another kind of shape, a slab for a sphere or a
    ///         capsule, a direction without a length, a slab whose low passes
    ///         its high, or a NaN; m3_errorLimit for a point past
    ///         M3_POSITION_LIMIT or an infinity; m3_errorStale for a stale
    ///         shape. Every refusal but a null world's counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_NODISCARD M3_API m3Result m3Shape_GetSubmergedPart(const m3World* world, m3ShapeId shape,
                                                          m3Pos3 surface, m3Vec3 up,
                                                          const m3Slab* slab,
                                                          m3SubmergedPart* partOut);

    /// Returns a sphere shape's geometry as it was created or last set, in
    /// the shape's frame.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The sphere; all zeros for a null world, and for a stale or null
    ///         id or another kind of shape, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Sphere m3Shape_GetSphere(const m3World* world, m3ShapeId shape);

    /// Returns a capsule shape's geometry as it was created or last set, in
    /// the shape's frame. A character's capsule reads back too.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The capsule; all zeros for a null world, and for a stale or
    ///         null id or another kind of shape, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Capsule m3Shape_GetCapsule(const m3World* world, m3ShapeId shape);

    /// Returns a plane shape's geometry as create stored it: the normal
    /// normalized and the offset as given.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The plane; all zeros for a null world, and for a stale or null
    ///         id or another kind of shape, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Plane m3Shape_GetPlane(const m3World* world, m3ShapeId shape);

    /// Reads the shape's transform relative to its body, the def's
    /// localPosition and localRotation as create stored them. Either out
    /// pointer may be null.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param positionOut  Receives the offset; zero for a null world, and for
    ///                     a stale or null id, which counts one misuse.
    /// @param rotationOut  Receives the rotation; the identity likewise.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API void m3Shape_GetLocalPose(const m3World* world, m3ShapeId shape, m3Vec3* positionOut,
                                     m3Quat* rotationOut);

    /// Lists a hull shape's vertices, in the shape's frame: the points the
    /// builder kept, at most 64, in the hull's own order. A box and a
    /// cylinder are hulls and list theirs. Creating a hull from them builds
    /// the same hull.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param verticesOut  Receives up to capacity vertices.
    /// @param capacity     verticesOut's length, at least 0.
    /// @return The hull's vertex count; 0 on a refusal: a null world, a stale
    ///         or null id, another kind of shape, a negative capacity or a
    ///         null verticesOut with a positive one, each counting one misuse
    ///         but a null world's.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3HullShape_GetVertices(const m3World* world, m3ShapeId shape,
                                           m3Vec3* verticesOut, int32_t capacity);

    /// Lists a mesh shape's vertices as create took them, in the shape's
    /// frame. A height field built as a mesh lists the vertices create made
    /// from its grid.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param verticesOut  Receives up to capacity vertices.
    /// @param capacity     verticesOut's length, at least 0.
    /// @return The mesh's vertex count; 0 on a refusal, as
    ///         m3HullShape_GetVertices lists them.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3MeshShape_GetVertices(const m3World* world, m3ShapeId shape,
                                           m3Vec3* verticesOut, int32_t capacity);

    /// Lists a mesh shape's triangles as create took them: three vertex
    /// indices each, counter-clockwise seen from outside.
    ///
    /// @param world       The world.
    /// @param shape       The shape.
    /// @param indicesOut  Receives up to capacity indices.
    /// @param capacity    indicesOut's length, at least 0.
    /// @return Three times the mesh's triangle count; 0 on a refusal, as
    ///         m3HullShape_GetVertices lists them.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3MeshShape_GetIndices(const m3World* world, m3ShapeId shape,
                                          uint16_t* indicesOut, int32_t capacity);

    /// Lists a height field shape's samples as create took them, row-major
    /// with x fastest, and reads its grid. Each of nxOut, nzOut and
    /// cellSizeOut may be null; each reads 0 on a refusal.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param heightsOut   Receives up to capacity samples.
    /// @param capacity     heightsOut's length, at least 0.
    /// @param nxOut        Receives the samples along x.
    /// @param nzOut        Receives the samples along z.
    /// @param cellSizeOut  Receives the sample spacing, meters.
    /// @return nx * nz; 0 on a refusal, as m3HullShape_GetVertices lists them.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3HeightFieldShape_GetHeights(const m3World* world, m3ShapeId shape,
                                                 float* heightsOut, int32_t capacity,
                                                 int32_t* nxOut, int32_t* nzOut,
                                                 float* cellSizeOut);

    /// Reads a voxel chunk's 4096 voxels in create's order, x fastest then
    /// y then z: each voxel's fill, 0 for an empty one and 1 to 255 for an
    /// occupied one (255 at create), and its payload, 0 for an empty one.
    /// Creating a chunk from the fills and payloads gives the same grid,
    /// with every fill whole. Each out pointer may be null.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param fillOut      Receives 4096 fills.
    /// @param payloadOut   Receives 4096 payloads.
    /// @param cellSizeOut  Receives the cell size, meters.
    /// @return The occupied voxel count; 0, with every output zero, for a
    ///         null world, and for a stale or null id or another kind of
    ///         shape, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3VoxelChunkShape_GetVoxels(const m3World* world, m3ShapeId shape,
                                               uint8_t* fillOut, uint16_t* payloadOut,
                                               float* cellSizeOut);

    /// Who touches this shape now: fills up to capacity entries and
    /// returns the total, which may exceed capacity; a NULL array with
    /// capacity 0 measures. A stale shape is a refusal. A refusal zeroes the array over its whole
    /// capacity; a success, an empty one included, writes only its entries; a list call only reads,
    /// so none is refused as busy. See m3ContactData. Each call goes
    /// through all pairs of the world; m3World_GetContactData gives every
    /// contact in one pass.
    /// A pair that touches in several directions has one entry, its
    /// strongest manifold: m3Shape_GetContactManifolds lists all of them.
    ///
    /// @param world     The world.
    /// @param shape     The shape.
    /// @param dataOut   Receives up to capacity contacts.
    /// @param capacity  dataOut's length, at least 0.
    /// @return The total number of the shape's touching contacts; 0 on a
    ///         refusal.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3Shape_GetContactData(const m3World* world, m3ShapeId shape,
                                          m3ContactData* dataOut, int32_t capacity);

    /// As m3Shape_GetContactData, with an entry for every manifold. A pair
    /// with a mesh, a height field or a voxel chunk has one for each
    /// direction it touches in, up to four, one after the other, its
    /// first one first. Every other pair has one.
    ///
    /// @param world     The world.
    /// @param shape     The shape.
    /// @param dataOut   Receives up to capacity manifolds.
    /// @param capacity  dataOut's length, at least 0.
    /// @return The total number of the shape's touching manifolds; 0 on a
    ///         refusal.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3Shape_GetContactManifolds(const m3World* world, m3ShapeId shape,
                                               m3ContactData* dataOut, int32_t capacity);

    /// Destroy one shape and rebuild the owner's mass books.
    /// Journaled; contacts involving the shape dissolve at the next
    /// step. Every sleeping body the shape overlaps wakes, and every one
    /// for a plane, so nothing stays in the air where it was; a sensor
    /// holds nothing and wakes none. The last shape leaves a shapeless dynamic body at unit
    /// mass. Refused with m3_errorLimit, counting no misuse, when a
    /// joint on the owner would pass its lever ratio at the mass left.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return m3_success; m3_errorLimit as above; m3_errorInvalid for a null
    ///         world, the null id or a character's capsule; m3_errorStale for a
    ///         gone shape; m3_errorBusy from host code the world is running.
    ///         Each refusal but the lever's and a null world's counts one
    ///         misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3DestroyShape(m3World* world, m3ShapeId shape);

    /// m3DestroyShape, but what sleeps on the shape stays asleep where it
    /// is, for ground that is streamed out and comes back. Such a body
    /// falls once something wakes it: a body that moves into it, a force, a
    /// setter, or a static shape created where it lies, which is what holds
    /// it when the ground is back. A dynamic body the shape belongs to
    /// wakes, as its mass is another. Journaled.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return As m3DestroyShape.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3DestroyShapeKeepAsleep(m3World* world, m3ShapeId shape);

    /// Runtime material setters, with the def's bounds. Journaled;
    /// contacts read materials at prepare, so changes bind from the
    /// next step. A sleeping stack keeps its old mix until something
    /// wakes it.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world     The world.
    /// @param shape     The shape.
    /// @param friction  The friction, finite and not negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_SetFriction(m3World* world, m3ShapeId shape, float friction);

    /// Returns the shape's friction.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The friction; 0 for a null world, and for a stale or null id,
    ///         which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API float m3Shape_GetFriction(const m3World* world, m3ShapeId shape);

    /// Sets the shape's restitution. Journaled; contacts read it at prepare,
    /// so it binds from the next step.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world        The world.
    /// @param shape        The shape.
    /// @param restitution  The restitution, 0 to 1e4.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_SetRestitution(m3World* world, m3ShapeId shape, float restitution);

    /// Returns the shape's restitution.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The restitution; 0 for a null world, and for a stale or null id,
    ///         which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API float m3Shape_GetRestitution(const m3World* world, m3ShapeId shape);

    /// Sets the shape's rolling resistance. Journaled; contacts read it at
    /// prepare, so it binds from the next step.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @param value  The resistance, finite and not negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_SetRollingResistance(m3World* world, m3ShapeId shape, float value);

    /// Returns the shape's rolling resistance.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The resistance; 0 for a null world, and for a stale or null id,
    ///         which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API float m3Shape_GetRollingResistance(const m3World* world, m3ShapeId shape);

    /// Set the density and rebuild the owning body's mass, center and
    /// inertia from all its shapes: a body's mass is always its shapes'.
    /// Journaled. Returns m3_success; m3_errorLimit when a dynamic
    /// body's total mass would pass M3_MASS_LIMIT or a joint on it its
    /// lever ratio, which changes nothing and counts no misuse;
    /// m3_errorStale for a stale id, m3_errorInvalid for the null id or a
    /// density that is not positive or is NaN, m3_errorLimit for one past
    /// M3_DENSITY_LIMIT or a shape below the mass floors, and m3_errorBusy
    /// inside a step callback, which change nothing and count one misuse.
    ///
    /// @param world    The world.
    /// @param shape    The shape.
    /// @param density  The density, kg/m^3.
    /// @return m3_success, or one of the refusals above.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3Shape_SetDensity(m3World* world, m3ShapeId shape, float density);

    /// Returns the shape's density.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return The density, kg/m^3; 0 for a null world, and for a stale or null
    ///         id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API float m3Shape_GetDensity(const m3World* world, m3ShapeId shape);

    /// Opt a shape into hit events / the pre-solve veto.
    /// Journaled; the flags are state and snapshot with the world.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @param flag   Whether the shape reports hit events.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_EnableHitEvents(m3World* world, m3ShapeId shape, bool flag);

    /// Returns whether the shape reports hit events.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return Whether it does; false for a null world, and for a stale or null
    ///         id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3Shape_IsHitEventsEnabled(const m3World* world, m3ShapeId shape);

    /// Opts the shape into the pre-solve veto. Journaled.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @param flag   Whether the pre-solve callback sees the shape's contacts.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_EnablePreSolveEvents(m3World* world, m3ShapeId shape, bool flag);

    /// Returns whether the shape takes part in the pre-solve veto.
    ///
    /// @param world  The world.
    /// @param shape  The shape.
    /// @return Whether it does; false for a null world, and for a stale or null
    ///         id, which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3Shape_IsPreSolveEventsEnabled(const m3World* world, m3ShapeId shape);

    /// The collision filter, changed at runtime: shapes it touched wake
    /// and every pair is filtered again on the next step. A dynamic
    /// shape's body wakes, and a static shape wakes every sleeping body
    /// it overlaps. Journaled.
    /// Returns m3_success; m3_errorLimit when the filter lets a shape of a
    /// dynamic body collide that did not, and its reach would pass the
    /// body's M3_CONTACT_LEVER_LIMIT, which changes nothing and counts no
    /// misuse; m3_errorStale for a stale id, m3_errorInvalid for the null
    /// id or a NULL world, and m3_errorBusy inside a step callback, which
    /// change nothing and count one misuse. GetFilter's out pointers may
    /// be NULL.
    ///
    /// @param world         The world.
    /// @param shape         The shape.
    /// @param categoryBits  The categories the shape belongs to.
    /// @param maskBits      The categories it collides with.
    /// @param groupIndex    The group; see m3ShapeDef.
    /// @return m3_success, or one of the refusals above.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3Shape_SetFilter(m3World* world, m3ShapeId shape,
                                                   uint64_t categoryBits, uint64_t maskBits,
                                                   int32_t groupIndex);

    /// Reads the shape's collision filter.
    ///
    /// @param world            The world.
    /// @param shape            The shape.
    /// @param categoryBitsOut  Receives the categories, 0 for a missing shape;
    ///                         may be null.
    /// @param maskBitsOut      Receives the mask, 0 for a missing shape; may be
    ///                         null.
    /// @param groupIndexOut    Receives the group, 0 for a missing shape; may
    ///                         be null.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API void m3Shape_GetFilter(const m3World* world, m3ShapeId shape, uint64_t* categoryBitsOut,
                                  uint64_t* maskBitsOut, int32_t* groupIndexOut);

    /// Conveyor: a world-frame surface velocity on the
    /// shape. Contacts drive B's tangential speed relative to A
    /// toward the difference of the two surfaces, within 1e5 m/s on
    /// every axis. Journaled; state, hashed when nonzero.
    /// A stale or null id, a refused value, or a call from host code the
    /// world is running changes nothing, is not journaled and counts one
    /// misuse.
    ///
    /// @param world     The world.
    /// @param shape     The shape.
    /// @param velocity  The surface velocity, m/s, world frame.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3Shape_SetSurfaceVelocity(m3World* world, m3ShapeId shape, m3Vec3 velocity);

    static const m3ShapeId m3_nullShapeId = {0, 0};

#ifdef __cplusplus
}
#endif

#endif // MAUL3D_SHAPE_H
