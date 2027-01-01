// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world: creation, stepping, tuning, snapshots, the command
// journal, queries, explosions, counters and diagnostics.

#ifndef MAUL3D_WORLD_H
#define MAUL3D_WORLD_H

#include "maul3d/core_math.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /// A world: everything the simulation holds, owned by the program
    /// through this pointer from m3CreateWorld to m3DestroyWorld. Worlds
    /// share nothing, so separate worlds may live on separate threads.
    ///
    /// A call that computes runs in the library's own floating-point
    /// setting, whatever the calling thread's is: it rounds to nearest,
    /// keeps subnormals and masks every exception, and gives the thread
    /// back its rounding mode and flush-to-zero and denormals-are-zero
    /// bits as they were. A host may run its threads in any setting and
    /// still gets the same bits. The host code a world runs (the
    /// allocator, the task hooks, the debug draw callbacks) runs in the
    /// thread's own setting, a task range sets the library's on whatever
    /// thread the host runs it, and the pre-solve callback runs in the
    /// library's, since its answer decides contacts.
    typedef struct m3World m3World;

    /// A box in world space, its corners 64-bit positions: what a body or
    /// shape covers, and the region a box query looks in.
    typedef struct m3WorldAabb
    {
        m3Pos3 lowerBound;
        m3Pos3 upperBound;
    } m3WorldAabb;

    /// The task interface: the HOST owns the threads, the
    /// library only describes work. enqueueTask receives a task
    /// function, the item count, and a minimum grain; the host splits
    /// [0, itemCount) into subranges, runs each range exactly once on
    /// any thread in any order, and returns an opaque handle that
    /// finishTask must block on. Determinism holds for ANY split and
    /// ANY schedule because parallel phases only ever write disjoint
    /// slots; the worker-twin gate proves it on every commit. Leave
    /// both hooks null for serial execution. A range can run the
    /// narrow phase, whose deepest calls, a height field's and a voxel
    /// chunk's pairs, keep under 56 KiB on the stack on x86-64, in a
    /// build with optimization and in one without: give the threads
    /// that run ranges at least 64 KiB of stack there, and the thread
    /// that calls the library at least 128 KiB. The solver's
    /// substeps are one task whose ranges join in working through its
    /// stages in order; a range may spin while other ranges finish a
    /// stage, but never waits for a range that has not started, so any
    /// schedule finishes, the ranges run inside enqueueTask or
    /// finishTask included.
    typedef void m3TaskFunction(int32_t startIndex, int32_t endIndex, void* taskContext);
    typedef void* m3EnqueueTaskFunction(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                                        void* taskContext, void* userContext);
    typedef void m3FinishTaskFunction(void* userTask, void* userContext);

    /// Query-side filter: a query behaves like a shape with
    /// these bits. A shape is visible to the query when the
    /// query's category intersects the shape's mask AND the
    /// shape's category intersects the query's mask. The default
    /// sees everything.
    typedef struct m3QueryFilter
    {
        M3_ALIGN8 uint64_t categoryBits;
        M3_ALIGN8 uint64_t maskBits;
    } m3QueryFilter;

    /// Returns the filter that sees every shape: every category and mask
    /// bit set.
    ///
    /// @return The filter.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3QueryFilter m3DefaultQueryFilter(void);

    /// World definition. Build with m3DefaultWorldDef so the cookie and
    /// the ABI version are valid; a zeroed or hand-rolled def is refused.
    typedef struct m3WorldDef
    {
        // The def's cookie and the ABI version stay the first two fields in
        // every version, so that m3CreateWorld can refuse a def of another
        // layout before it reads anything else.
        int32_t internalValue;
        // M3_ABI_VERSION of the headers the program was built with.
        uint32_t version;
        m3Vec3 gravity; // m/s^2, within 1e4 on every axis
        int32_t bodyCapacity;
        int32_t shapeCapacity;
        int32_t meshCapacity; // static triangle-mesh slots (24 KB each)
        int32_t jointCapacity;
        int32_t voxelCapacity;     // voxel chunk slots
        int32_t characterCapacity; // character controllers
        int32_t vehicleCapacity;   // raycast vehicles
        int32_t softBodyCapacity;  // XPBD lattices
        // Broadphase pairs a step can hold, up to M3_MAX_PAIR_CAPACITY; 0
        // means 8 per shape of shapeCapacity, the default. A step that
        // finds more keeps what touched in the last step first, then what is
        // nearest, and drops the rest for that step: the shapes of a dropped
        // pair get no contact. Of a dense heap of thin bodies some 18 pairs a
        // body are near and 5 touch. m3Counters.touchingDropped tells when
        // the table is full of what touches; raise this then. A pair takes 1.5 KB, so
        // the default is 12 KB for each shape: set it lower for a world
        // whose shapes mostly stand and never meet, as the trees of a wood.
        int32_t pairCapacity;
        m3EnqueueTaskFunction* enqueueTask; // both null = serial (the default)
        m3FinishTaskFunction* finishTask;
        void* userTaskContext;
        // Tuning knobs. All journaled-settable at runtime too;
        // they are engine STATE: snapshots carry them and replays
        // reproduce them.
        float contactHertz;         // contact softness frequency (30), up to 1e5; a step
                                    // takes at most 3/16 of its substeps' rate
        float contactDampingRatio;  // contact softness damping (10), up to 1e4
        float contactPushMaxSpeed;  // max depenetration speed (3), up to 1e5
        float restitutionThreshold; // impact speed under it: no bounce (1)
        float maximumLinearSpeed;   // hard velocity cap (400), up to 1e5
        float maximumAngularSpeed;  // spin cap, rad/s, unless a body opts out; up to 1e5
        bool enableSleep;           // islands may sleep (default true)
        bool enableContinuous;      // the continuous phase runs (default true)
        float hitEventThreshold;    // hit events need approach speed
                                    // above this (default 1)
        // The allocator the world keeps for its lifetime; zeroed means the
        // C library's.
        m3Allocator allocator;
        // Further manifolds a step can hold, up to M3_MAX_PAIR_CAPACITY; 0
        // means a quarter of the pairs, the default. A shape that touches a
        // mesh, a height field or a voxel chunk in several directions has
        // one for each direction after the first, up to three. The world
        // takes the room, 196 bytes each, with its first such shape: a
        // world without one takes none. The default goes by all pairs,
        // since which of them will touch such ground is not known when
        // the world is made. They also share pairCapacity with the pairs.
        // To size it, run your busiest scene and read
        // m3Counters.furtherCount: up to one for each shape on rough
        // ground is usual. Where the room runs out, the pairs of the lower
        // shape slots have theirs, the others keep their first manifold as
        // in 1.9, and m3Counters.furtherDropped counts what was left out.
        int32_t furtherCapacity;
        // Hull slots that take their memory with the world, 5.8 KB each, up
        // to shapeCapacity; 0, the default, takes a slot's with its first
        // hull. Equal hulls, a box's among them, share a slot, and what a
        // destroyed one leaves serves the next. A create of a box asks the
        // allocator only beyond the most slots the world has held so far and
        // this reserve: with shapeCapacity here it never does. A create of a
        // hull, a cylinder, a mesh, a height field or a voxel chunk asks for
        // more than that, and so do a restore and a replay.
        int32_t hullReserve;
    } m3WorldDef;

    /// The library's world defaults: gravity (0, -10, 0), 1024 bodies,
    /// 2048 shapes, 64 joints, 4 meshes, 4 voxel chunks, 4 characters, 2
    /// vehicles, no task hooks, the C library's allocator, and the def
    /// cookie, with version left 0. Call m3DefaultWorldDef instead, which
    /// stamps the version of the program's headers.
    ///
    /// @return The defaults, with version 0.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3WorldDef m3DefaultWorldDefValues(void);

    /// The world defaults, stamped with M3_ABI_VERSION of the headers the
    /// program is built with, so m3CreateWorld can refuse a def made for
    /// another minor version's binary interface.
    static inline m3WorldDef m3DefaultWorldDef(void)
    {
        m3WorldDef def = m3DefaultWorldDefValues();
        def.version = M3_ABI_VERSION;
        return def;
    }

    /// Creates a world. The checks run in order: a null worldOut, then the
    /// CPU, which must run the library's SIMD backend, then the def's
    /// cookie, its version and the rest of its fields. A def whose step
    /// scratch, sized at its capacities, would pass 2 GiB is refused before
    /// anything is allocated; when the allocator refuses, nothing is left
    /// allocated. The world takes the scratch a step needs here, about 1,030
    /// bytes per pair of pairCapacity, 302 per body and 1,883 per joint on a
    /// 64-bit target (m3MemoryUsage.scratchCapacity), so no step asks the
    /// allocator. *worldOut is null on any failure. No world exists yet, so
    /// no refusal counts misuse.
    ///
    /// @param def       The def, from m3DefaultWorldDef.
    /// @param worldOut  Receives the new world.
    /// @return m3_success; m3_errorUnsupported for a CPU that cannot run the
    ///         library's SIMD backend; m3_errorInvalid for a null def or
    ///         worldOut, a def m3DefaultWorldDef did not make, a body, shape,
    ///         mesh, joint, voxel, character, vehicle or soft body capacity of
    ///         0 or less, a negative pairCapacity, furtherCapacity or
    ///         hullReserve, only one of enqueueTask and finishTask, an allocator with only one of
    ///         alloc and free, a restitution or hit event threshold that is
    ///         negative or not
    ///         finite, a NaN gravity component, or a contact hertz, damping
    ///         ratio, push speed or maximum linear or angular speed that is not
    ///         positive or is NaN; m3_errorVersion for a def version other than
    ///         M3_ABI_VERSION; m3_errorLimit for a shapeCapacity past
    ///         M3_MAX_SHAPE_CAPACITY, a pairCapacity or furtherCapacity past
    ///         M3_MAX_PAIR_CAPACITY, a hullReserve past shapeCapacity, a
    ///         voxelCapacity past M3_MAX_VOXEL_CAPACITY, a gravity
    ///         component past M3_ACCEL_LIMIT, a contact hertz past M3_HERTZ_LIMIT, a damping ratio
    ///         past M3_RATIO_LIMIT, or a push speed or speed cap past M3_SPEED_LIMIT, infinities
    ///         included; m3_errorCapacity for a step scratch past 2 GiB or an allocator that
    ///         refuses the world.
    /// @par Thread safety
    /// Safe from any thread; def's allocator is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateWorld(const m3WorldDef* def, m3World** worldOut);

    /// Destroys a world and everything it owns; ids it issued mean nothing
    /// after. Null is a no-op. Called from host code the world is running,
    /// it destroys nothing and counts one misuse.
    ///
    /// @param world  The world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3DestroyWorld(m3World* world);

    /// Set the gravity vector, within 1e4 m/s^2 on every axis.
    /// Journaled; sleeping islands stay asleep until disturbed.
    /// A null world does nothing. A NaN gravity component, or one past 1e4
    /// m/s^2 or infinite, or a call from host code the world is running,
    /// changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world    The world.
    /// @param gravity  The gravity, m/s^2, within 1e4 on every axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetGravity(m3World* world, m3Vec3 gravity);

    /// Rebuild the broadphase tree top down, balanced. Bulk shape
    /// creation grows the tree one insertion at a time and can leave it
    /// lopsided; call this once after building a level and queries walk
    /// a balanced tree instead.
    /// Deterministic and journaled: the rebuilt shape is a pure
    /// function of the live shapes, so twins and replays agree.
    /// Returns m3_errorCapacity, with the tree unchanged and nothing
    /// recorded, when the world's allocator refuses the scratch.
    ///
    /// @param world  The world.
    /// @return m3_success; m3_errorCapacity as above; m3_errorInvalid for a
    ///         null world; m3_errorBusy from host code the world is running,
    ///         which counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_RebuildBroadphase(m3World* world);

// Water volume slots per world: a fixed, small table. A create past it
// is refused with m3_errorCapacity.
#define M3_MAX_WATER_VOLUMES 8

    /// A water volume: a world-anchored axis-aligned box of
    /// still or flowing water. The surface is the box top; there is
    /// no fluid simulation BY LAW. Rigid bodies inside get buoyancy
    /// proportional to their submerged bounds, drag toward the flow
    /// velocity, and torque about their submerged centroid; the
    /// model is deliberately approximate and deterministically so.
    typedef struct m3WaterVolumeDef
    {
        m3WorldAabb bounds;    // upper above lower on every axis, each within 1e15 m
        float density;         // kg/m3; 1000 is water, > 0 and at most 1e6
        float linearDrag;      // per-second rate toward the flow, >= 0
        float angularDrag;     // per-second spin damping, >= 0
        m3Vec3 flow;           // current velocity, world frame, within 1e5 m/s
        int32_t internalValue; // from m3DefaultWaterVolumeDef
    } m3WaterVolumeDef;

    typedef struct m3WaterVolumeId
    {
        uint32_t index1;
        uint32_t generation;
    } m3WaterVolumeId;

    static const m3WaterVolumeId m3_nullWaterVolumeId = {0, 0};

    /// Returns a water volume def with the defaults: the unit box at the
    /// origin, density 1000, linear drag 2, angular drag 1 and no flow.
    ///
    /// @return The def, with the cookie m3CreateWaterVolume checks.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3WaterVolumeDef m3DefaultWaterVolumeDef(void);

    /// Creates a water volume. A box past M3_POSITION_LIMIT, a density past
    /// M3_DENSITY_LIMIT or
    /// a flow past M3_SPEED_LIMIT returns m3_errorLimit, any other bad
    /// field m3_errorInvalid.
    /// Up to M3_MAX_WATER_VOLUMES per world; journaled, snapshotted, hashed
    /// off-default. Creating or destroying a volume wakes every
    /// body whose bounds touch it (the tide moves things).
    ///
    /// @param world      The world.
    /// @param def        The def, from m3DefaultWaterVolumeDef.
    /// @param volumeOut  Receives the new id; any failure leaves the null id
    ///                   there when it is not null.
    /// @return m3_success; m3_errorInvalid for a null world, def or volumeOut,
    ///         a def m3DefaultWaterVolumeDef did not make, a box that is empty
    ///         or inverted on an axis, a NaN bound or flow, a density that is
    ///         not positive or is NaN, or a drag that is not finite or is
    ///         negative; m3_errorLimit as above, infinities included;
    ///         m3_errorCapacity past M3_MAX_WATER_VOLUMES; m3_errorBusy from
    ///         host code the world is running. Every refusal but a full table's
    ///         and a null world's counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3CreateWaterVolume(m3World* world, const m3WaterVolumeDef* def,
                                                     m3WaterVolumeId* volumeOut);

    /// Destroys a water volume, waking the bodies it touches. Journaled.
    ///
    /// @param world   The world.
    /// @param volume  The volume.
    /// @return m3_success; m3_errorInvalid for a null world or the null id;
    ///         m3_errorStale for a gone volume; m3_errorBusy from host code the
    ///         world is running. Each refusal but a null world's counts one
    ///         misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3DestroyWaterVolume(m3World* world, m3WaterVolumeId volume);

    /// Returns whether the id names a live water volume of this world.
    ///
    /// @param world   The world; null gives false.
    /// @param volume  The id.
    /// @return Whether the volume is alive.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3WaterVolume_IsValid(const m3World* world, m3WaterVolumeId volume);

    /// Current gravity.
    ///
    /// @param world  The world.
    /// @return The gravity, m/s^2; zero for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Vec3 m3World_GetGravity(const m3World* world);

    /// Contact softness tuning: frequency (hertz, up to 1e5), damping
    /// ratio (up to 1e4) and the maximum depenetration speed (up to 1e5
    /// m/s), each positive. Journaled. Static contacts
    /// use twice the frequency: a soft row against something
    /// immovable stores energy under a tall stack.
    /// A step takes at most 3/16 of its substeps' rate, 45 Hz at 240
    /// substeps a second: a low stack of stiffer contacts shakes.
    /// A null world does nothing. A hertz, damping ratio or push speed that is
    /// not positive or is NaN, or past 1e5, 1e4 or 1e5 or infinite, or a call
    /// from host code the world is running, changes nothing, is not journaled
    /// and counts one misuse.
    ///
    /// @param world         The world.
    /// @param hertz         The contact frequency, hertz.
    /// @param dampingRatio  The contact damping ratio.
    /// @param pushMaxSpeed  The maximum depenetration speed, m/s.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetContactTuning(m3World* world, float hertz, float dampingRatio,
                                         float pushMaxSpeed);

    /// Impact speed below the threshold does not bounce. Journaled.
    /// A null world does nothing. A negative or non-finite threshold, or a call
    /// from host code the world is running, changes nothing, is not journaled
    /// and counts one misuse.
    ///
    /// @param world  The world.
    /// @param value  The threshold, m/s, finite and not negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetRestitutionThreshold(m3World* world, float value);

    /// Hard cap on any body's linear speed, applied every substep:
    /// positive and at most 1e5 m/s, the speed the step holds every
    /// body within. Journaled.
    /// A null world does nothing. A cap that is not positive or is NaN, or past
    /// 1e5 or infinite, or a call from host code the world is running, changes
    /// nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param value  The cap, m/s.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetMaximumLinearSpeed(m3World* world, float value);

    /// Hard cap on any body's angular speed in rad/s, applied every
    /// substep. The default (800) is a catastrophe guard, not a
    /// gameplay clamp; bodies flagged with
    /// m3Body_EnableFastRotation bypass it. Positive and at most 1e5
    /// rad/s; the step holds every body, flagged or not, within 1e5
    /// rad/s. Journaled.
    /// A null world does nothing. A cap that is not positive or is NaN, or past
    /// 1e5 or infinite, or a call from host code the world is running, changes
    /// nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param value  The cap, rad/s.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetMaximumAngularSpeed(m3World* world, float value);

    /// Turn island sleeping on or off. Turning it OFF wakes every
    /// sleeping body. Journaled.
    /// A null world does nothing; a call from host code the world is
    /// running changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param flag   Whether islands may sleep.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_EnableSleep(m3World* world, bool flag);

    /// Whether island sleeping is enabled.
    ///
    /// @param world  The world.
    /// @return Whether it is; false for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_IsSleepEnabled(const m3World* world);

    /// Turn the continuous phase (CCD) on or off. Journaled.
    /// A null world does nothing; a call from host code the world is
    /// running changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param flag   Whether the continuous phase runs.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_EnableContinuous(m3World* world, bool flag);

    /// Whether the continuous phase is enabled.
    ///
    /// @param world  The world.
    /// @return Whether it is; false for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_IsContinuousEnabled(const m3World* world);

    /// Wind: a deterministic field applied to soft-body
    /// particles as proportional drag toward the wind velocity.
    /// The gust is a sine of an ACCUMULATED phase (state, in the
    /// snapshot), so rollbacks resume the exact same wave: no host
    /// randomness exists anywhere in it. speed zero disables.
    /// direction must be near-unit when speed is nonzero; speed is
    /// within 1e5 m/s, gustHertz within 1e5 and gustScale within 1e4,
    /// each non-negative, on the call and on replay alike. The wind
    /// blows soft particles, and rigid bodies once m3World_SetWindDrag
    /// gives it a drag. Journaled.
    /// A null world does nothing. A non-finite direction, a negative or NaN
    /// speed, gust frequency or gust scale, one past 1e5, 1e5 or 1e4 or
    /// infinite, or a direction whose squared length is outside [0.99, 1.01]
    /// while the speed is not zero, or a call from host code the world is
    /// running, changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world      The world.
    /// @param direction  The wind's direction, near unit; it is stored at unit length.
    /// @param speed      The wind speed, m/s; 0 disables.
    /// @param gustHertz  The gust frequency, hertz.
    /// @param gustScale  The gust's share of the speed.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetWind(m3World* world, m3Vec3 direction, float speed, float gustHertz,
                                float gustScale);

    /// The wind's pull on rigid bodies. While the wind blows, each awake
    /// dynamic body's velocity is drawn toward the wind's velocity at a
    /// rate of drag times the body's area over its mass, per second: a
    /// light body with a broad face drifts sooner than a dense one. A
    /// body's area is its shapes' volume over twice its reach from its
    /// center, two thirds of a ball's disk. The wind wakes no sleeping
    /// body. A drag of 0, the default, leaves rigid bodies alone.
    /// Journaled.
    /// A null world does nothing. A drag that is negative, not finite or
    /// past 1e4, or a call from host code the world is running, changes
    /// nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param drag   The pull, in kilograms per square meter per second.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetWindDrag(m3World* world, float drag);

    /// Returns the wind's pull on rigid bodies.
    ///
    /// @param world  The world.
    /// @return The drag; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API float m3World_GetWindDrag(const m3World* world);

    /// Reads the wind back as m3World_SetWind set it. Each out pointer may
    /// be null; a null world writes zeros.
    ///
    /// @param world         The world.
    /// @param directionOut  Receives the direction.
    /// @param speedOut      Receives the speed, m/s.
    /// @param gustHertzOut  Receives the gust frequency, hertz.
    /// @param gustScaleOut  Receives the gust's share of the speed.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API void m3World_GetWind(const m3World* world, m3Vec3* directionOut, float* speedOut,
                                float* gustHertzOut, float* gustScaleOut);

    /// Returns the wind's velocity at the current step, the gust included:
    /// what the next step blows soft particles and rigid bodies toward, so
    /// foliage, cloth and particles can follow the same wave. Zero while the
    /// wind does not blow.
    ///
    /// @param world  The world.
    /// @return The velocity, m/s; zero for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Vec3 m3World_GetWindVelocity(const m3World* world);

    /// Advance the simulation: collide, then the Soft Step solver
    /// with the given substep count (1..256) over dt, 1e-4 to 10
    /// seconds; out of range refuses loudly. Deterministic: same
    /// inputs, same bits, on every platform and backend. Journaled.
    /// THE THREADING CONTRACT. Per world:
    /// one writer at a time; Step and every mutating call demand
    /// exclusive access to that world. Between steps, any number of
    /// concurrent READERS (queries, casts, getters, snapshot) may
    /// run on the same world from any threads. DISTINCT worlds are
    /// fully independent: stepping two worlds on two host threads
    /// is supported and bit-identical to stepping them serially
    /// (the concurrency suite proves it; the TSAN cell polices it).
    /// The library keeps no process-wide state, so worlds may be
    /// created and destroyed on any threads at once. Reading a world
    /// WHILE it steps is undefined.
    ///
    /// A step never asks the allocator: the world took the scratch a
    /// step needs at its capacities when it was created. Returns
    /// m3_errorInvalid for a NULL world, a NaN dt, a dt of zero or below
    /// or fewer than one substep, m3_errorLimit for a dt below
    /// M3_MIN_STEP or above M3_STEP_LIMIT, an infinite one included, or
    /// more than M3_MAX_SUBSTEPS substeps, and m3_errorBusy when called
    /// from host code the world is running; each changes nothing. A step that finds more
    /// broadphase pairs than m3WorldDef.pairCapacity holds still runs
    /// whole and returns m3_success: it keeps what touched in the last
    /// step first, then what is nearest, and the shapes of each pair it
    /// drops get no contact that step.
    /// m3Counters.pairsDropped counts the drops, and touchingDropped those of
    /// steps whose table was full of pairs that touch or reach ground.
    ///
    /// @param world         The world.
    /// @param dt            The step, seconds.
    /// @param substepCount  The solver substeps, 1 to M3_MAX_SUBSTEPS.
    /// @return m3_success, or one of the refusals above, each counting one
    ///         misuse but a null world's.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_Step(m3World* world, float dt, int32_t substepCount);

    /// Snapshot and rollback, first-class from day one. The format is
    /// portable and versioned: field blocks in little-endian order, laid
    /// out the same on every target, after a header carrying the state
    /// prefix (the writing release's M3_ABI_VERSION and the format's
    /// number), a config hash (solver revision, precision, FP policy),
    /// the world's capacities and how much of them is in use, which is
    /// what the blocks hold. Only the releases of the minor
    /// version that wrote a snapshot read it, and 1.13 one of 1.12.1:
    /// restore refuses another
    /// minor version, format or config with m3_errorVersion and another
    /// world shape with m3_errorFormat, restores in place, and the restored world
    /// resimulates bit-exactly. Before any byte lands, every block is
    /// checked: out-of-range indices and counts, flags that are not
    /// flags, and non-finite state refuse with m3_errorFormat and leave
    /// the world as it was. Then the structures are checked as wholes:
    /// restore refuses, the same way, any snapshot whose links, lists,
    /// pools, trees or per-record values this engine could not have
    /// written (id pools, body to shape and joint lists, the broadphase
    /// tree, the contact pairs, shared content and its reference counts,
    /// and the records of characters, vehicles, soft bodies and joints),
    /// and any value past the limit its create or setter keeps (the
    /// magnitude limits of docs/user/limits.md), positions included:
    /// creates place every body and soft particle within 1e15 m and the
    /// step holds it there. Replay and restore take a shape's geometry only in the form
    /// its create leaves it. Mass, center, inertia and
    /// extents are not stored; restore rebuilds them from each body's
    /// type and shapes. A world restore accepts steps, queries and
    /// snapshots like one the API built.
    /// Snapshot writes what is in use into any buffer it fits in, and sets
    /// *bytesOut to its length, which is what to keep and send. It zeroes the
    /// rest of the buffer up to the capacity of the call or to
    /// m3World_GetSnapshotSize, whichever is less, so name a capacity near
    /// what the world takes where time counts.
    /// m3World_GetSnapshotSize is the most a snapshot takes with the
    /// world's meshes, hulls and height fields as they are, however many
    /// bodies, pairs and tree nodes come into use, so a buffer of that size
    /// always fits. A capacity of 0, the buffer null or not, asks for the
    /// exact length: it returns m3_errorCapacity and sets *bytesOut, the one
    /// failure that does. Every other, a null world's included, leaves
    /// *bytesOut zero and zeroes the buffer over
    /// its whole capacity, so no part of a refused snapshot reads as a
    /// valid one. Sizes are 64-bit and
    /// have no cap of their own: a world that fits memory snapshots. On a
    /// 32-bit target Restore refuses a size past SIZE_MAX with
    /// m3_errorInvalid before it forms a pointer.
    ///
    /// @param world  The world.
    /// @return The most bytes a snapshot of it takes; -1 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int64_t m3World_GetSnapshotSize(const m3World* world);

    /// Writes the world's snapshot, as described above.
    ///
    /// @param world     The world.
    /// @param buffer    Receives the snapshot, and zeros behind it. May be null
    ///                  with a capacity of 0 to measure.
    /// @param capacity  buffer's length in bytes.
    /// @param bytesOut  Receives the snapshot's length, also with a capacity
    ///                  of 0.
    /// @return m3_success; m3_errorInvalid for a null world or bytesOut, or a
    ///         null buffer with a capacity other than 0; m3_errorCapacity for a buffer the snapshot
    ///         does not fit in, which counts no misuse but for a negative capacity. The invalid
    ///         refusals count one misuse but a null world's.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_NODISCARD M3_API m3Result m3World_Snapshot(const m3World* world, void* buffer,
                                                  int64_t capacity, int64_t* bytesOut);

    /// Restores a snapshot into this world in place, as described above.
    ///
    /// @param world  The world.
    /// @param data   The snapshot, as m3World_Snapshot wrote it.
    /// @param size   data's length in bytes, at least the snapshot's own; what
    ///               lies behind that is not read.
    /// @return m3_success; m3_errorInvalid for a null world, a negative size,
    ///         one this target cannot address, or null data with a positive
    ///         size; m3_errorVersion or m3_errorFormat as above, which count no
    ///         misuse; m3_errorCapacity, counting no misuse, for an allocator
    ///         that refuses the scratch the checks take or the staged content;
    ///         m3_errorBusy from host code the world is running. A refusal
    ///         leaves the world as it was, and the invalid and busy refusals
    ///         count one misuse but a null world's.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_Restore(m3World* world, const void* data, int64_t size);

    /// Contact events: begin fires on the step two shapes
    /// first touch, end fires on the step they separate. Derived from
    /// the canonical pair walk, so replay produces the identical
    /// stream. Pointers are valid until the next step or restore.
    /// Destroying a shape emits no end event (the id would be stale);
    /// events are transient observers and never snapshot state.
    typedef struct m3ContactBeginEvent
    {
        m3ShapeId shapeIdA; // the lower shape index of the pair
        m3ShapeId shapeIdB;
    } m3ContactBeginEvent;

    typedef struct m3ContactEndEvent
    {
        m3ShapeId shapeIdA; // ids as they were when the touch ended
        m3ShapeId shapeIdB;
    } m3ContactEndEvent;

    /// A hit event: two shapes collided with approach speed above the
    /// world threshold. Emitted at most once per contact per step, for
    /// the fastest-approaching manifold point, and only when either
    /// shape opted in (m3Shape_EnableHitEvents).
    typedef struct m3ContactHitEvent
    {
        m3ShapeId shapeIdA;
        m3ShapeId shapeIdB;
        m3Pos3 point;        // approximate contact point, world space
        m3Vec3 normal;       // from shape A to shape B
        float approachSpeed; // relative normal speed at impact, > 0
    } m3ContactHitEvent;

    /// The contact streams of the LAST step, in canonical deterministic
    /// order. Arrays are world-owned and valid until the next step,
    /// restore, or world destruction (restore clears them: events are
    /// observations, not state). Hits beyond capacity still simulate;
    /// only their events drop, and hitsDropped says how many.
    typedef struct m3ContactEvents
    {
        const m3ContactBeginEvent* beginEvents;
        const m3ContactEndEvent* endEvents;
        const m3ContactHitEvent* hitEvents;
        int32_t beginCount;
        int32_t endCount;
        int32_t hitCount;
        int32_t hitsDropped;
    } m3ContactEvents;

    /// Returns the last step's contact events.
    ///
    /// @param world  The world.
    /// @return The streams, owned by the world; empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3ContactEvents m3World_GetContactEvents(const m3World* world);

    /// A shape that began overlapping a sensor during a step. Two sensors
    /// never detect each other, so every sensor event has exactly one
    /// sensor. Begin and end events pair up as contact events do.
    typedef struct m3SensorBeginEvent
    {
        m3ShapeId sensorShapeId;
        m3ShapeId visitorShapeId; // the shape inside the sensor
        M3_ALIGN8 uint64_t step;  // the step the event belongs to
    } m3SensorBeginEvent;

    /// A shape that stopped overlapping a sensor during a step.
    typedef struct m3SensorEndEvent
    {
        m3ShapeId sensorShapeId; // ids as they were when the overlap ended
        m3ShapeId visitorShapeId;
        M3_ALIGN8 uint64_t step;
    } m3SensorEndEvent;

    /// Sensor overlap events, the same law as contact events but in
    /// their own streams (a sensor touch is not a contact), in canonical
    /// pair order. An event's step is m3World_GetStepCount before that
    /// step: the first step's events carry 0.
    typedef struct m3SensorEvents
    {
        const m3SensorBeginEvent* beginEvents;
        const m3SensorEndEvent* endEvents;
        int32_t beginCount;
        int32_t endCount;
    } m3SensorEvents;

    /// Returns the last step's sensor events.
    ///
    /// @param world  The world.
    /// @return The streams, owned by the world; empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3SensorEvents m3World_GetSensorEvents(const m3World* world);

    /// A fragment-spawn event: a voxel edit disconnected an
    /// island from its chunk's base layer (y = 0 voxels anchor a
    /// chunk; an island with no path to the base cannot stand). The
    /// engine REMOVES the island from the grid as part of the edit's
    /// state transition and emits this event; it never spawns bodies
    /// (what a fragment becomes is the host's decision; the
    /// usual recipe feeds the island's voxels to the built-in
    /// QuickHull and creates a hull body). Events and recipes are
    /// valid until the next step, restore, or edit-free frame
    /// boundary of your choosing; the next m3World_Step clears them.
    typedef struct m3FragmentEvent
    {
        m3ShapeId chunkShapeId;
        int32_t voxelCount;

        /// Range into m3FragmentEvents.recipe: chunk-local linear
        /// voxel indices (v = x + 16 * (y + 16 * z)). recipeStart is
        /// -1 when the recipe buffer overflowed (the event and the
        /// removal still happened; the bounds below still describe
        /// the island).
        int32_t recipeStart;
        int32_t recipeCount;
        m3Vec3 localCenter;    /// island center of mass, chunk frame
        m3Pos3 worldCenter;    /// the same point in world space at emit time
        float mass;            /// at density one: cell volume times the summed fill / 255
        uint8_t lowerBound[3]; /// island voxel bounds, inclusive
        uint8_t upperBound[3];
    } m3FragmentEvent;

    /// The fragment events of the last step and their recipe buffer.
    /// Islands beyond the event capacity are still removed from the
    /// grid (state transitions stay pure); only their events drop, and
    /// fragmentsDropped says how many.
    typedef struct m3FragmentEvents
    {
        const m3FragmentEvent* fragmentEvents;
        const uint16_t* recipe;
        int32_t fragmentCount;
        int32_t recipeCount;
        int32_t fragmentsDropped;
    } m3FragmentEvents;

    /// Returns the last step's fragment events.
    ///
    /// @param world  The world.
    /// @return The streams, owned by the world; empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3FragmentEvents m3World_GetFragmentEvents(const m3World* world);

    /// Hit events require approach speed above this. Journaled.
    /// A null world does nothing. A negative or non-finite threshold, or a call
    /// from host code the world is running, changes nothing, is not journaled
    /// and counts one misuse.
    ///
    /// @param world  The world.
    /// @param value  The threshold, m/s, finite and not negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetHitEventThreshold(m3World* world, float value);

    /// A body move event: one per body that MOVED this step
    /// (every mover), in ascending body order, carrying the post-step
    /// transform. fellAsleep marks the step a body drops off; a
    /// sleeping body emits nothing until it wakes. Render sync reads
    /// this instead of polling every body.
    typedef struct m3BodyMoveEvent
    {
        m3BodyId bodyId;
        m3Transform transform;
        bool fellAsleep;
    } m3BodyMoveEvent;

    typedef struct m3BodyEvents
    {
        const m3BodyMoveEvent* moveEvents;
        int32_t moveCount;
    } m3BodyEvents;

    /// Returns the last step's body move events.
    ///
    /// @param world  The world.
    /// @return The streams, owned by the world; empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3BodyEvents m3World_GetBodyEvents(const m3World* world);

    /// A joint break event. The id is already stale when the
    /// event is read: the joint destroyed itself. Use it as a key,
    /// not a handle.
    typedef struct m3JointBreakEvent
    {
        m3JointId jointId;
    } m3JointBreakEvent;

    typedef struct m3JointEvents
    {
        const m3JointBreakEvent* breakEvents;
        int32_t breakCount;
    } m3JointEvents;

    /// Returns the last step's joint break events.
    ///
    /// @param world  The world.
    /// @return The streams, owned by the world; empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3JointEvents m3World_GetJointEvents(const m3World* world);

    /// Pre-solve veto: called during contact preparation, in
    /// canonical pair order, for pairs where either shape opted in
    /// (m3Shape_EnablePreSolveEvents). Return false to disable the contact
    /// for THIS step (the one-way platform tool): it stays listed as
    /// touching, with impulses of 0. point is the deepest contact point,
    /// normal points from shape A to shape B.
    ///
    /// THE DETERMINISM CONTRACT, LOUD: the callback MUST be a pure
    /// function of its arguments (and of host state that is itself
    /// bit-identical on every run). A journal replay never calls it:
    /// each replayed step applies the vetoes its recording made. A
    /// resimulation from a snapshot does call it, so register the SAME
    /// pure callback before resimulating; a callback that consults a
    /// clock, a random source, or mutable host state breaks
    /// bit-exactness and that breakage is YOURS. The engine calls it
    /// from the serial prepare pass, never from workers.
    typedef bool m3PreSolveFunction(m3ShapeId shapeA, m3ShapeId shapeB, m3Pos3 point, m3Vec3 normal,
                                    void* context);

    /// Register (or clear with NULL) the pre-solve callback. The
    /// REGISTRATION is host wiring (never journaled, never snapshot
    /// state), but the DECISIONS are not: every veto a step makes
    /// is journaled as that step's annex, so a replay (m3replay verify
    /// included) applies each step's recorded vetoes, none for a step
    /// that recorded none, and lands on the recorded bits. A replay
    /// never calls the callback, installed or not; do not expect
    /// callbacks to fire under replay.
    /// A null world does nothing; a call from host code the world is
    /// running changes nothing and counts one misuse.
    ///
    /// @param world    The world.
    /// @param fn       The callback, or null to clear it.
    /// @param context  Passed to every call of fn.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_SetPreSolveCallback(m3World* world, m3PreSolveFunction* fn, void* context);

    /// One hit of a ray or shape cast, from a closest cast or from
    /// m3World_CastRayAll: origin in world doubles, translation =
    /// direction times reach, fraction in [0, 1] along the translation.
    /// Ties break to the lower shape index. A zero translation misses.
    typedef struct m3CastHit
    {
        m3ShapeId shapeId;
        m3Pos3 point;   // the world hit point
        m3Vec3 normal;  // the world surface normal; zero on initial overlap
        float fraction; // the hit is origin + fraction * translation
        /// The material group of the mesh triangle or height field cell
        /// struck, as m3MeshShape_SetMaterials or
        /// m3HeightFieldShape_SetMaterials painted it (0 when unpainted),
        /// so a hit can tell grass from rock on one terrain; 0 on any
        /// other shape.
        int32_t material;
        /// Which triangle of a mesh was struck, counted as the create was
        /// given them (its corners are indices[3 * element] and the two
        /// after it), or which cell of a height field, x fastest, as
        /// m3HeightFieldShape_SetMaterials counts them (cell x, z is
        /// z * (nx - 1) + x); -1 on any other shape. Of several met at the
        /// same fraction it is the lowest, on every target. Where a shape
        /// cast begins in overlap it is the lowest one overlapped. A mesh that
        /// m3CreateHeightFieldMeshShape made has two triangles for each
        /// cell, 2 * cell and the next.
        int32_t element;
    } m3CastHit;

    /// The mover toolkit: pure queries and a pure plane
    /// solver for hosts that roll their own character movers (the
    /// engine's kinematic controller remains the built-in path).
    /// A mover is a vertical capsule: center, half height between
    /// the cap centers, radius.
    typedef struct m3MoverPlane
    {
        m3ShapeId shapeId;
        m3Vec3 normal;    // from the shape toward the mover
        float separation; // gap along the normal; negative = overlap
    } m3MoverPlane;

/// Planes past this count take no part in the solve.
#define M3_MAX_MOVER_PLANES 16

    typedef struct m3MoverMove
    {
        m3Vec3 translation;
        uint32_t pressed; // bit i: plane i stops part of the wish
    } m3MoverMove;

    /// Cast the mover capsule along a translation; the closest
    /// blocking hit (sensors are invisible to movers), with the
    /// closest casts' contract below.
    ///
    /// @param world        The world.
    /// @param center       The capsule's center.
    /// @param halfHeight   Half the distance between the cap centers, not
    ///                     negative.
    /// @param radius       The capsule's radius.
    /// @param translation  The move to cast along.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the capsule hits a shape. hitOut is cleared first and
    ///         holds the hit only on true. A null hitOut, or a null world, a
    ///         center that is not finite, a half height that is negative or not
    ///         finite, a radius that is not finite or not positive, or a
    ///         translation that is NaN or past M3_CAST_LIMIT on an axis, is
    ///         refused: it returns false and counts one misuse, but a null
    ///         world counts none.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastMover(const m3World* world, m3Pos3 center, float halfHeight,
                                  float radius, m3Vec3 translation, m3CastHit* hitOut);

    /// m3World_CastMover for a mover that does not meet everything: only what
    /// the filter sees stops it. Give the mover's own body a category that the
    /// filter leaves out.
    ///
    /// @param world        The world.
    /// @param center       The capsule's center.
    /// @param halfHeight   Half the distance between the cap centers, not
    ///                     negative.
    /// @param radius       The capsule's radius.
    /// @param translation  The move to cast along.
    /// @param filter       Which shapes the capsule meets.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the capsule hits a shape; what m3World_CastMover refuses,
    ///         this refuses in the same way.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastMoverFiltered(const m3World* world, m3Pos3 center, float halfHeight,
                                          float radius, m3Vec3 translation, m3QueryFilter filter,
                                          m3CastHit* hitOut);

    /// Collect contact planes for the mover at rest: every shape
    /// within `skin` of the capsule contributes one plane, the lowest
    /// shape indexes first in ascending order. Like every list call it
    /// writes at most capacity entries and returns the total, which may
    /// exceed capacity; a NULL array with capacity 0 measures. A refused
    /// list call returns 0 and zeroes the array over its whole capacity,
    /// so no entry of an earlier call is read as the answer, and zeroed
    /// ids are null ids; a successful answer, an empty one included,
    /// writes only its entries and leaves the rest of the array as it
    /// was. A list call only reads, so none is refused as busy. Pass the
    /// smaller of the two to m3SolveMover.
    ///
    /// A capsule that overlaps something by more than 1 mm gets the planes of
    /// one way out: to the nearest place where the whole of it is clear, so
    /// that the shapes of a floor or a corner do not each push their own way.
    /// The way goes through no wall: the capsule's middle line passes nothing
    /// that it is outside of. Where the line is in something, no side is known
    /// to be the right one, so it may pass what the capsule overlaps, but not
    /// a ceiling above, which the capsule does not touch. One whose whole line
    /// is in something may pass anything. Where no such place is within twice the capsule's length,
    /// or only one further than sixty times the overlap, each shape pushes for itself, and a mesh,
    /// a height field and a voxel chunk push up where the line is in them. The side a capsule came
    /// from is not known: a wall whose middle has passed the line lets it out behind. Meet a fast
    /// one with a cast.
    ///
    /// Static bodies shape that way together. A kinematic or a dynamic body does
    /// not: each of its shapes gives its own plane, whatever else there is. So a
    /// host may leave out the planes of its character's own body by their
    /// shapeId, and the others stay right. A static shape that is left out
    /// afterwards has still shaped the way: m3World_CollideMoverFiltered is for
    /// what the mover does not meet.
    ///
    /// A moving shape whose inside the middle line is in pushes straight up, and
    /// not to its nearest side: a door that the capsule stands in, or a lift that
    /// has come down past its middle. Of a ball or a capsule that is so only where
    /// the line meets its middle. And a capsule that is sunk by more than its
    /// radius into a moving platform of several shapes may be pushed from one into
    /// the next.
    ///
    /// A capsule with no way out looks for one in every call, which takes a
    /// hundred times as long as the call for one that stands on the ground.
    ///
    /// @param world       The world.
    /// @param center      The capsule's center.
    /// @param halfHeight  Half the distance between the cap centers.
    /// @param radius      The capsule's radius.
    /// @param skin        How far from the capsule a shape still counts.
    /// @param planesOut   Receives up to capacity planes.
    /// @param capacity    planesOut's length, at least 0.
    /// @return The total number of planes; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center that is not finite, a half height or
    ///         skin that is negative or not finite, or a radius that is not
    ///         finite or not positive.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CollideMover(const m3World* world, m3Pos3 center, float halfHeight,
                                        float radius, float skin, m3MoverPlane* planesOut,
                                        int32_t capacity);

    /// m3World_CollideMover for a host that says what its mover meets: a shape
    /// that the filter does not see gives no plane and shapes no way out, as if
    /// it were not there. Give the mover's own body a category that the filter
    /// leaves out, or it is taken for something the mover is stuck in.
    ///
    /// Since no body here is the mover's own, a moving one that the middle line
    /// is in shapes the way as a static one does: a door lets the mover out at
    /// its nearest side, a lift does not push it up through itself, and a
    /// platform of several shapes lets it out on top. Use it wherever a mover can
    /// be inside what moves. The planes give the whole way at once: a platform
    /// that has pressed a mover into a ceiling lets it out beside itself, a
    /// meter off in one move. A host that shows that as a walk takes a part of
    /// the move in each step and asks again.
    ///
    /// @param world       The world.
    /// @param center      The capsule's center.
    /// @param halfHeight  Half the distance between the cap centers.
    /// @param radius      The capsule's radius.
    /// @param skin        How far from the capsule a shape still counts.
    /// @param filter      Which shapes the capsule meets.
    /// @param planesOut   Receives up to capacity planes.
    /// @param capacity    planesOut's length, at least 0.
    /// @return The total number of planes; what m3World_CollideMover refuses,
    ///         this refuses in the same way.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CollideMoverFiltered(const m3World* world, m3Pos3 center,
                                                float halfHeight, float radius, float skin,
                                                m3QueryFilter filter, m3MoverPlane* planesOut,
                                                int32_t capacity);

    /// The closest translation to the wish that no plane blocks, and
    /// the planes it rests on. Pure function, world-free. Only the
    /// first M3_MAX_MOVER_PLANES planes take part. Where they leave no clear
    /// move, as between a floor and a ceiling that press, the one with the
    /// least overlaps is taken, and the way along them stays open.
    ///
    /// @param wish    The wanted translation.
    /// @param planes  The planes, as m3World_CollideMover wrote them.
    /// @param count   The number of planes.
    /// @return The move and its pressed planes; the wish unchanged with no
    ///         plane pressed for a null planes, a count below 1 or a wish that
    ///         is not finite. No world is involved, so nothing counts misuse.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3MoverMove m3SolveMover(m3Vec3 wish, const m3MoverPlane* planes, int32_t count);

    /// The velocity closest to the given one that no pressed plane
    /// opposes: what is left after hitting them. Pure function.
    ///
    /// @param velocity  The velocity to clip.
    /// @param planes    The planes m3SolveMover saw.
    /// @param count     The number of planes.
    /// @param pressed   m3MoverMove.pressed from that solve.
    /// @return The clipped velocity; velocity unchanged for a null planes, a
    ///         count below 1, a velocity that is not finite, or no pressed bit
    ///         below both count and M3_MAX_MOVER_PLANES.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3Vec3 m3ClipMoverVelocity(m3Vec3 velocity, const m3MoverPlane* planes, int32_t count,
                                      uint32_t pressed);

    /// Every query takes an m3QueryFilter and sees the shapes a shape
    /// with those bits would touch; m3DefaultQueryFilter sees them
    /// all. The closest front-face hit along origin + t * translation
    /// for t in [0, 1]: rays MISS shapes they start inside or exactly
    /// on (front faces only); ask m3World_TestPoint for containment.
    /// Every closest cast clears hitOut first, then returns true on a
    /// hit and writes it there, or returns false and leaves it zeroed:
    /// on a miss, and on a hostile input or a null world, which count
    /// one misuse. A null hitOut returns false and counts one misuse.
    ///
    /// @param world        The world.
    /// @param origin       The ray's start.
    /// @param translation  The ray's direction times its reach.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the ray hits a shape. hitOut is cleared first and holds
    ///         the hit only on true. A null hitOut, or a null world, an origin
    ///         that is not finite or a translation that is NaN or past
    ///         M3_CAST_LIMIT on an axis, is refused: it returns false and
    ///         counts one misuse, but a null world counts none. A zero
    ///         translation is a clean miss.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastRayClosest(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                                       m3QueryFilter filter, m3CastHit* hitOut);

    /// Every ray hit along the translation, one entry point per
    /// shape, sorted by fraction (ties to the lower shape index). It
    /// writes the nearest capacity hits and returns the total, which
    /// may exceed capacity; a NULL array with capacity 0 measures.
    /// A refusal zeroes the array over its whole capacity; a success, an empty one included, writes
    /// only its entries; a list call only reads, so none is refused as busy.
    ///
    /// @param world        The world.
    /// @param origin       The ray's start.
    /// @param translation  The ray's direction times its reach.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitsOut      Receives up to capacity hits, nearest first.
    /// @param capacity     hitsOut's length, at least 0.
    /// @return The total number of hits found; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, an origin that is not finite, a zero
    ///         translation, or a translation that is NaN or past M3_CAST_LIMIT
    ///         on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CastRayAll(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                                      m3QueryFilter filter, m3CastHit* hitsOut, int32_t capacity);

    /// Closest-hit shape casts: sweep a sphere or a capsule along a
    /// translation. fraction is the earliest touch in [0, 1]; a cast
    /// that STARTS overlapped hits at fraction zero with a zero
    /// normal (the documented start-inside contract; rays instead
    /// MISS shapes they start inside, front faces only).
    /// Generic convex casts: a box (with orientation) or a
    /// caller point cloud (2 to M3_MAX_CAST_POINTS points, base-relative) swept along
    /// a translation, skinless. Same contracts as every cast: the
    /// earliest touch in [0, 1], start-overlapped reports fraction
    /// zero with a zero normal, hostile inputs miss. A single point
    /// is a ray: use the ray casts.
    /// The answers hold for a cast shape up to 600 km across; a larger
    /// one can hit what it only passes.
    ///
    /// @param world        The world.
    /// @param center       The box's center.
    /// @param halfExtents  The box's half extents, each positive.
    /// @param rotation     The box's rotation, near unit; used at unit length.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the box hits a shape. hitOut is cleared first and holds
    ///         the hit only on true. A null hitOut, or a null world, a center
    ///         or translation that is not finite, a half extent that is not
    ///         finite or not positive, a rotation that is not finite or whose
    ///         squared length is not within 2 percent of 1, or a translation
    ///         that is NaN or past M3_CAST_LIMIT on an axis, is refused: it
    ///         returns false and counts one misuse, but a null world counts
    ///         none.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastBoxClosest(const m3World* world, m3Pos3 center, m3Vec3 halfExtents,
                                       m3Quat rotation, m3Vec3 translation, m3QueryFilter filter,
                                       m3CastHit* hitOut);

    /// Sweeps a point cloud's hull along a translation; see above.
    ///
    /// @param world        The world.
    /// @param base         The point the cloud is relative to.
    /// @param points       The cloud, base-relative.
    /// @param count        The number of points, 2 to M3_MAX_CAST_POINTS.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the hull hits a shape. hitOut is cleared first and holds
    ///         the hit only on true. A null hitOut, or a null world, null
    ///         points, a count outside 2 to M3_MAX_CAST_POINTS, a base, point
    ///         or translation that is not finite, or a translation that is NaN
    ///         or past M3_CAST_LIMIT on an axis, is refused: it returns false
    ///         and counts one misuse, but a null world counts none.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastHullClosest(const m3World* world, m3Pos3 base, const m3Vec3* points,
                                        int32_t count, m3Vec3 translation, m3QueryFilter filter,
                                        m3CastHit* hitOut);

    /// Sweeps a sphere along a translation; see above.
    ///
    /// @param world        The world.
    /// @param center       The sphere's center.
    /// @param radius       The sphere's radius.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the sphere hits a shape. hitOut is cleared first and
    ///         holds the hit only on true. A null hitOut, or a null world, a
    ///         center that is not finite, a radius that is not finite or not
    ///         positive, or a translation that is NaN or past M3_CAST_LIMIT on
    ///         an axis, is refused: it returns false and counts one misuse, but
    ///         a null world counts none.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastSphereClosest(const m3World* world, m3Pos3 center, float radius,
                                          m3Vec3 translation, m3QueryFilter filter,
                                          m3CastHit* hitOut);

    /// Sweeps a capsule along a translation; see above.
    ///
    /// @param world        The world.
    /// @param center       The capsule's center.
    /// @param point1       The first segment end, relative to center.
    /// @param point2       The second segment end, relative to center.
    /// @param radius       The capsule's radius.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitOut       Receives the closest hit.
    /// @return Whether the capsule hits a shape. hitOut is cleared first and
    ///         holds the hit only on true. A null hitOut, or a null world, a
    ///         center or point that is not finite, a radius that is not finite
    ///         or is negative, or a translation that is NaN or past
    ///         M3_CAST_LIMIT on an axis, is refused: it returns false and
    ///         counts one misuse, but a null world counts none.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API bool m3World_CastCapsuleClosest(const m3World* world, m3Pos3 center, m3Vec3 point1,
                                           m3Vec3 point2, float radius, m3Vec3 translation,
                                           m3QueryFilter filter, m3CastHit* hitOut);

    /// Every shape a sphere's sweep meets, one hit a shape and its earliest,
    /// sorted by fraction (ties to the lower shape index), sensors among
    /// them. A shape the sphere overlaps at the start stands first, with
    /// fraction zero and a zero normal. The first hit is the one
    /// m3World_CastSphereClosest gives. It writes the nearest capacity hits
    /// and returns the total, which may exceed capacity; a NULL array with
    /// capacity 0 measures. A refusal zeroes the array over its whole
    /// capacity; a success, an empty one included, writes only its entries.
    /// The three below do the same with their shapes.
    ///
    /// @param world        The world.
    /// @param center       The sphere's center.
    /// @param radius       The sphere's radius.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitsOut      Receives up to capacity hits, nearest first.
    /// @param capacity     hitsOut's length, at least 0.
    /// @return The total number of hits found; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center that is not finite, a radius that is
    ///         not finite or not positive, or a translation that is NaN or past
    ///         M3_CAST_LIMIT on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CastSphereAll(const m3World* world, m3Pos3 center, float radius,
                                         m3Vec3 translation, m3QueryFilter filter,
                                         m3CastHit* hitsOut, int32_t capacity);

    /// Every shape a capsule's sweep meets; see m3World_CastSphereAll.
    ///
    /// @param world        The world.
    /// @param center       The capsule's center.
    /// @param point1       The first segment end, relative to center.
    /// @param point2       The second segment end, relative to center.
    /// @param radius       The capsule's radius.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitsOut      Receives up to capacity hits, nearest first.
    /// @param capacity     hitsOut's length, at least 0.
    /// @return The total number of hits found; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center or point that is not finite, a radius
    ///         that is not finite or is negative, or a translation that is NaN
    ///         or past M3_CAST_LIMIT on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CastCapsuleAll(const m3World* world, m3Pos3 center, m3Vec3 point1,
                                          m3Vec3 point2, float radius, m3Vec3 translation,
                                          m3QueryFilter filter, m3CastHit* hitsOut,
                                          int32_t capacity);

    /// Every shape a box's sweep meets; see m3World_CastSphereAll.
    ///
    /// @param world        The world.
    /// @param center       The box's center.
    /// @param halfExtents  The box's half extents, each positive.
    /// @param rotation     The box's rotation, near unit; used at unit length.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitsOut      Receives up to capacity hits, nearest first.
    /// @param capacity     hitsOut's length, at least 0.
    /// @return The total number of hits found; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center that is not finite, a half extent that
    ///         is not finite or not positive, a rotation that is not finite or
    ///         whose squared length is not within 2 percent of 1, or a
    ///         translation that is NaN or past M3_CAST_LIMIT on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CastBoxAll(const m3World* world, m3Pos3 center, m3Vec3 halfExtents,
                                      m3Quat rotation, m3Vec3 translation, m3QueryFilter filter,
                                      m3CastHit* hitsOut, int32_t capacity);

    /// Every shape the sweep of a point cloud's hull meets; see
    /// m3World_CastSphereAll.
    ///
    /// @param world        The world.
    /// @param base         The point the cloud is relative to.
    /// @param points       The cloud, base-relative.
    /// @param count        The number of points, 2 to M3_MAX_CAST_POINTS.
    /// @param translation  The sweep.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param hitsOut      Receives up to capacity hits, nearest first.
    /// @param capacity     hitsOut's length, at least 0.
    /// @return The total number of hits found; 0 on a refusal, which zeroes the
    ///         array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, null points, a count outside 2 to
    ///         M3_MAX_CAST_POINTS, a base or point that is not finite, or a
    ///         translation that is NaN or past M3_CAST_LIMIT on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_CastHullAll(const m3World* world, m3Pos3 base, const m3Vec3* points,
                                       int32_t count, m3Vec3 translation, m3QueryFilter filter,
                                       m3CastHit* hitsOut, int32_t capacity);

    /// The first shape (lowest index) the filter sees whose volume
    /// contains the point, or the null id. A disabled body's shapes are
    /// skipped. Meshes are open surfaces and never contain points;
    /// planes are solid half spaces.
    ///
    /// @param world   The world.
    /// @param point   The point.
    /// @param filter  The query filter; m3DefaultQueryFilter sees every shape.
    /// @return The shape's id; the null id when no shape holds the point, and
    ///         for a null world or a point that is not finite, which counts one
    ///         misuse but a null world's.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3ShapeId m3World_TestPoint(const m3World* world, m3Pos3 point, m3QueryFilter filter);

    /// The overlap queries write the lowest capacity shape ids in
    /// ascending shape index order and return the total, which may
    /// exceed capacity; a NULL array with capacity 0 measures. A NULL
    /// array with a positive capacity or a negative capacity refuses.
    /// A refusal zeroes the array over its whole capacity; a success, an empty one included, writes
    /// only its entries; a list call only reads, so none is refused as busy. Shapes whose tight
    /// bounds overlap the box. A box with a non-finite bound, or with its lower bound above its
    /// upper bound on any axis, is refused: the call returns 0, zeroes the array and counts one
    /// misuse. A flat or one-point box, lower equal to upper on an axis, is a valid query.
    ///
    /// @param world     The world.
    /// @param box       The box.
    /// @param filter    The query filter; m3DefaultQueryFilter sees every
    ///                  shape.
    /// @param idsOut    Receives up to capacity shape ids, in ascending shape
    ///                  index order.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of shapes found; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a bound that is not finite, or a lower bound
    ///         above the upper bound on an axis.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_OverlapAabb(const m3World* world, m3WorldAabb box, m3QueryFilter filter,
                                       m3ShapeId* idsOut, int32_t capacity);

    /// Shapes within reach of the sphere (exact per family).
    ///
    /// @param world     The world.
    /// @param center    The sphere's center.
    /// @param radius    The sphere's radius.
    /// @param filter    The query filter; m3DefaultQueryFilter sees every
    ///                  shape.
    /// @param idsOut    Receives up to capacity shape ids, in ascending shape
    ///                  index order.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of shapes found; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center that is not finite, or a radius that is
    ///         not finite or not positive.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_OverlapSphere(const m3World* world, m3Pos3 center, float radius,
                                         m3QueryFilter filter, m3ShapeId* idsOut, int32_t capacity);

    /// The exact overlap family: capsule, oriented box, and
    /// raw convex cloud queries with the same contract as the
    /// sphere: shapes within EXACT reach (GJK per candidate, planes
    /// and voxel/mesh handled per family), ascending shape index,
    /// filtered, read-only. The capsule's two points are relative to
    /// its center. Clouds carry base-relative points (the cast
    /// convention), at most 64 of them. A box's rotation is within a
    /// percent of unit length, as the box cast's: any other refuses.
    ///
    /// @param world     The world.
    /// @param center    The capsule's center.
    /// @param point1    The first segment end, relative to center.
    /// @param point2    The second segment end, relative to center.
    /// @param radius    The capsule's radius.
    /// @param filter    The query filter; m3DefaultQueryFilter sees every
    ///                  shape.
    /// @param idsOut    Receives up to capacity shape ids, in ascending shape
    ///                  index order.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of shapes found; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center or point that is not finite, or a
    ///         radius that is not finite or is negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_OverlapCapsule(const m3World* world, m3Pos3 center, m3Vec3 point1,
                                          m3Vec3 point2, float radius, m3QueryFilter filter,
                                          m3ShapeId* idsOut, int32_t capacity);

    /// Shapes within exact reach of an oriented box; see above.
    ///
    /// @param world        The world.
    /// @param center       The box's center.
    /// @param halfExtents  The box's half extents, each positive.
    /// @param rotation     The box's rotation, near unit; used at unit length.
    /// @param filter       The query filter; m3DefaultQueryFilter sees every
    ///                     shape.
    /// @param idsOut       Receives up to capacity shape ids, in ascending
    ///                     shape index order.
    /// @param capacity     idsOut's length, at least 0.
    /// @return The total number of shapes found; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, a center that is not finite, a half extent that
    ///         is not finite or not positive, or a rotation that is not finite
    ///         or whose squared length is not within 2 percent of 1.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_OverlapBox(const m3World* world, m3Pos3 center, m3Vec3 halfExtents,
                                      m3Quat rotation, m3QueryFilter filter, m3ShapeId* idsOut,
                                      int32_t capacity);

    /// Shapes within exact reach of a point cloud's hull, inflated by a
    /// radius; see above.
    ///
    /// @param world     The world.
    /// @param base      The point the cloud is relative to.
    /// @param points    The cloud, base-relative.
    /// @param count     The number of points, 1 to 64.
    /// @param radius    The inflation radius, not negative.
    /// @param filter    The query filter; m3DefaultQueryFilter sees every
    ///                  shape.
    /// @param idsOut    Receives up to capacity shape ids, in ascending shape
    ///                  index order.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of shapes found; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity or a null array with
    ///         a positive one, null points, a count outside 1 to 64, a base or
    ///         point that is not finite, or a radius that is not finite or is
    ///         negative.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_OverlapHull(const m3World* world, m3Pos3 base, const m3Vec3* points,
                                       int32_t count, float radius, m3QueryFilter filter,
                                       m3ShapeId* idsOut, int32_t capacity);

    /// Explosion definition: one journaled call pushes every
    /// dynamic convex shape in range. The impulse scales with the
    /// area the shape shows to the blast,
    /// fades linearly to zero across the falloff band past the
    /// radius, wakes everything it reaches, and may be negative for
    /// an implosion. Spheres, capsules, and hulls respond; meshes
    /// and planes are static; voxel chunks couple through charges.
    typedef struct m3ExplosionDef
    {
        m3Pos3 position;      // world-space center, within 1e15 m
        m3QueryFilter filter; // which shapes the blast may touch
        float radius;         // full-impulse radius, >= 0
        float falloff;        // fade band past the radius, >= 0
        float impulsePerArea; // impulse per m^2 of facing area, within 1e10
        float voxelCarve;     // carve radius into voxel chunks, 0 = off
        float softPush;       // soft particle push scale, default 1, within 1e4
        int32_t internalValue;
    } m3ExplosionDef;

    /// Returns a def with pinned defaults (10 m radius, 5 m falloff,
    /// zero impulse, no carve, soft push 1, open filter) and a valid
    /// cookie.
    ///
    /// @return The def, with the cookie m3World_Explode checks.
    /// @par Thread safety
    /// Safe from any thread.
    M3_API m3ExplosionDef m3DefaultExplosionDef(void);

    /// Apply the explosion now. Journaled; hostile defs apply
    /// nothing and journal nothing. Every push leaves its body within
    /// 1e5 m/s and rad/s.
    /// A null world does nothing. A null def, one m3DefaultExplosionDef did
    /// not make, a position that is not finite or past 1e15 m, a radius,
    /// falloff or voxel carve that is negative or not finite, an impulse per
    /// area that is NaN or past 1e10 either way, a soft push that is NaN or
    /// past 1e4 either way, or a call from host code the world is running,
    /// changes nothing, is not journaled and counts one misuse.
    ///
    /// @param world  The world.
    /// @param def    The def, from m3DefaultExplosionDef.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_API void m3World_Explode(m3World* world, const m3ExplosionDef* def);

    /// FNV-1a 64 over the deterministic state in canonical slot order:
    /// the step count, gravity and any tuning off its default, every id
    /// pool's identity (liveness, generations, free queue), and the
    /// bodies, shapes (the height field each one reads, voxel grids and
    /// mesh paint included), characters, soft bodies, vehicles, joints
    /// (limits, motors and collide flags included), water volumes and
    /// persistent contacts. Mesh geometry and height field samples are
    /// left out, since nothing changes them after create, and so are
    /// derived data and observers (trees, events, counters, the
    /// profile). The value every gate compares.
    ///
    /// @param world  The world.
    /// @return The hash; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API uint64_t m3World_Hash(const m3World* world);

    /// Every live body or joint, up to capacity ids in ascending slot
    /// order; returns the total, which may exceed capacity, and a NULL
    /// array with capacity 0 measures. A refusal zeroes the array over its whole capacity; a
    /// success, an empty one included, writes only its entries; a list call only reads, so none is
    /// refused as busy.
    ///
    /// @param world     The world.
    /// @param idsOut    Receives up to capacity body ids.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of live bodies; 0 on a refusal, which zeroes
    ///         the array over its capacity and counts one misuse but a null
    ///         world's: a null world, a negative capacity, or a null array with
    ///         a positive one.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_GetBodies(const m3World* world, m3BodyId* idsOut, int32_t capacity);

    /// Every live joint, as m3World_GetBodies lists the bodies.
    ///
    /// @param world     The world.
    /// @param idsOut    Receives up to capacity joint ids.
    /// @param capacity  idsOut's length, at least 0.
    /// @return The total number of live joints; 0 on a refusal, as
    ///         m3World_GetBodies lists them.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_GetJoints(const m3World* world, m3JointId* idsOut, int32_t capacity);

    /// Returns the number of steps taken, which is snapshot state.
    ///
    /// @param world  The world.
    /// @return The step count; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API uint64_t m3World_GetStepCount(const m3World* world);

    /// Live contact readback: one manifold of a pair of shapes that
    /// touch, in canonical pair order. Pure observer data; points are
    /// world space at read time.
    typedef struct m3ContactData
    {
        m3ShapeId shapeIdA;
        m3ShapeId shapeIdB;
        m3Vec3 normal; // from shape A toward shape B
        int32_t pointCount;
        m3Pos3 points[4];
        float separations[4];    // negative = penetration
        float normalImpulses[4]; // last step's warm-start payload
    } m3ContactData;

    /// Lists the solid contacts touching now, in canonical pair order, those
    /// of sleeping bodies too. A pair that touches in several directions has
    /// one entry, its strongest manifold. It goes through the world's pairs once, so
    /// ask it once a step for what every body touches: m3Body_GetContactData
    /// and m3Shape_GetContactData go through all of them for one. Sensor
    /// overlaps are not contacts and are left out.
    ///
    /// @param world     The world.
    /// @param dataOut   Receives up to capacity contacts; zeros over the
    ///                  whole capacity on a refusal. May be null with a
    ///                  capacity of 0 to measure.
    /// @param capacity  dataOut's length, at least 0.
    /// @return The number of touching contacts, which may exceed capacity; 0
    ///         on a refusal.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API int32_t m3World_GetContactData(const m3World* world, m3ContactData* dataOut,
                                          int32_t capacity);

    /// Live-world counters: pure observer data. Reading them
    /// never touches the simulation, the snapshot, or the hash. The
    /// count fields are themselves deterministic (twins report
    /// identical counts); islandCount and colorCount describe the last
    /// completed step and are zero before it. The step scratch is in
    /// m3World_GetMemoryUsage and the snapshot size in
    /// m3World_GetSnapshotSize.
    typedef struct m3Counters
    {
        int32_t bodyCount;
        int32_t shapeCount;
        int32_t jointCount;
        int32_t contactCount; // live broadphase pairs with manifolds
        int32_t awakeCount;   // awake, enabled dynamic bodies
        int32_t islandCount;  // dynamic islands in the last step
        int32_t colorCount;   // solver graph colors in the last step
        int32_t characterCount;
        int32_t vehicleCount;
        int32_t softBodyCount;
        int32_t voxelChunkCount;
        int32_t hullCount; // interned hull slabs
        int32_t meshCount; // interned mesh slabs
        int32_t treeHeight;
        int64_t allocCount;   // blocks the world took from its allocator, cumulative
        int64_t freeCount;    // blocks it gave back, cumulative
        uint64_t misuseCount; // stale-id, wrong-kind or bad-argument refusals, cumulative
        // Voxel edits refused with m3_errorLimit because the chunk's
        // surface would merge into more than M3_MAX_VOXEL_SURFACE_BOXES
        // boxes, cumulative; each changed nothing and journaled nothing.
        // A counter, not state: it is not hashed or snapshotted, and a
        // restore or a replay's back-out leaves it as it is, so a replay
        // refused after an edit was refused leaves it higher.
        uint64_t voxelEditsRefused;
        // Explosion carves m3World_Explode skipped for the same bound,
        // cumulative; each left its chunk as it was while the blast's
        // impulses still landed, and no status told the caller. A
        // counter, not state, like voxelEditsRefused.
        uint64_t voxelCarvesDropped;
        // Broadphase pairs a step found and had no room for, cumulative
        // (m3WorldDef.pairCapacity): the shapes of each got no contact
        // that step. What touches is dropped last, so most of these were only
        // near; touchingDropped below tells when it may hurt. Every step counts
        // those of sleeping bodies again. A counter, not state, like
        // voxelEditsRefused.
        uint64_t pairsDropped;
        // Pushes the step lands on a body, a character's, a soft
        // particle's or a wheel's, whose float velocity or spin was not
        // finite and that were taken again in double, cumulative; each
        // still left the body within the speed limit. A counter, not
        // state: it is not hashed or snapshotted, and a restore or a
        // replay's back-out leaves it as it is.
        uint64_t heldPushRetakeCount;
        // Further manifolds of the last step (m3WorldDef.furtherCapacity),
        // and those there was no room for, over all steps. The second is a
        // counter, not state, like pairsDropped.
        int32_t furtherCount;
        uint64_t furtherDropped;
        // Those of pairsDropped from steps whose table was full of pairs that
        // touch or reach ground, cumulative: two bodies that come near each
        // other then get no contact and sink into each other. Raise
        // m3WorldDef.pairCapacity when this grows. A counter, not state, like
        // pairsDropped.
        uint64_t touchingDropped;
    } m3Counters;

    /// Returns the world's counters.
    ///
    /// @param world  The world.
    /// @return The counters; zeros for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Counters m3World_GetCounters(const m3World* world);

    /// Per-world memory accounting, computed
    /// on demand so it cannot drift: persistentBytes is the fixed
    /// array footprint decided at create (pools, tree, and every
    /// snapshot-walked array), contentBytes is the live
    /// count-derived payload (mesh vertices/indices/flags, mesh BVH
    /// nodes, heightfield samples, the surface tree each voxel slot
    /// takes with its first chunk, 5.8 KB for each slot that has held a
    /// hull, which equal hulls share, or that m3WorldDef.hullReserve took),
    /// and the scratch numbers are the
    /// step arena's capacity and last high-water mark. The step
    /// itself allocates nothing else.
    typedef struct m3MemoryUsage
    {
        int64_t persistentBytes;
        int64_t contentBytes;
        int32_t scratchCapacity;
        int32_t scratchPeak;
    } m3MemoryUsage;

    /// Returns the world's memory accounting.
    ///
    /// @param world  The world.
    /// @return The usage; zeros for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3MemoryUsage m3World_GetMemoryUsage(const m3World* world);

    /// Wall-clock milliseconds per phase of the last completed step,
    /// measured with a monotonic clock for observation only. Never
    /// deterministic, never hashed, never serialized; zero before
    /// the first step, and a step that stalls keeps the previous
    /// profile.
    typedef struct m3Profile
    {
        float step;        // the whole of m3World_Step
        float vehicles;    // suspension and drivetrain pass
        float broadphase;  // pair update
        float narrowphase; // manifold generation
        float events;      // contact/sensor event merge walk
        float prepare;     // sizing, sweep capture, island wake
        float solve;       // constraint preparation and substeps
        float continuous;  // CCD sweeps including voxel TOI
        float sleep;       // island sleep pass
        float characters;  // rider carry
        float softBodies;  // the soft body pass
    } m3Profile;

    /// Returns the last completed step's profile.
    ///
    /// @param world  The world.
    /// @return The profile; zeros for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M3_API m3Profile m3World_GetProfile(const m3World* world);

    /// Journal: every mutation of the world is a discrete recorded op,
    /// and replaying the stream through the same internal functions
    /// reproduces the world bit for bit. Start hands the world a
    /// caller-owned buffer (m3_errorState while a journal is already
    /// running); Stop sets *bytesOut to the bytes written, or returns
    /// m3_errorCapacity when the buffer overflowed (m3_errorState when
    /// none was running), and any failure leaves *bytesOut zero but a
    /// stop refused as busy, which leaves it as it was; Replay applies a stream to this
    /// world. A tape is laid out the same on every target (little-endian, each record as on x86-64)
    /// and never holds a def's padding, so the same calls write the same bytes anywhere. It starts
    /// with the 16-byte state prefix, written when the journal starts, so the buffer holds at least
    /// 16 bytes and a session of no op is those 16. Only the releases of the minor version that
    /// wrote a tape replay it.
    /// Sizes are 64-bit; on a 32-bit target Start refuses a capacity, and Replay a size, past
    /// SIZE_MAX with m3_errorInvalid.
    ///
    /// @param world     The world.
    /// @param buffer    The caller's buffer the tape is written into.
    /// @param capacity  buffer's length in bytes, at least 16.
    /// @return m3_success; m3_errorInvalid for a null world or buffer, a
    ///         capacity below 16 or one this target cannot address;
    ///         m3_errorState while a journal runs; m3_errorBusy from host code
    ///         the world is running. Each refusal but a null world's counts one
    ///         misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_StartJournal(m3World* world, void* buffer,
                                                      int64_t capacity);

    /// Stops the journal and reports the tape's length, as described
    /// above.
    ///
    /// @param world     The world.
    /// @param bytesOut  Receives the tape's length in bytes.
    /// @return m3_success; m3_errorCapacity when the buffer overflowed;
    ///         m3_errorInvalid for a null world or bytesOut; m3_errorState when
    ///         no journal runs; m3_errorBusy from host code the world is
    ///         running. Each refusal but an overflow's and a null world's
    ///         counts one misuse.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_StopJournal(m3World* world, int64_t* bytesOut);

    /// Replay a recorded session into this world. ATOMIC: on any
    /// refusal the world is restored to its pre-call state; a
    /// half-applied session is impossible. Returns m3_errorVersion for a
    /// tape another minor version wrote, m3_errorFormat for a damaged tape
    /// (truncation, corruption, an op that cannot re-mint its recorded
    /// id) and m3_errorCapacity when the world's
    /// allocator refuses what the replay or one of its ops needs.
    /// The back-out is taken before the first op so that it cannot
    /// fail: for the whole call the replay holds a snapshot of the
    /// world (at most m3World_GetSnapshotSize bytes) and a second copy of its
    /// mesh and height field content and mesh trees (about
    /// contentBytes of m3World_GetMemoryUsage) and arrays sized by the
    /// mesh, hull, height field and voxel slots in use. A tape that fits a tight allocator without
    /// that headroom is refused with m3_errorCapacity before any op runs.
    ///
    /// @param world  The world.
    /// @param data   The tape.
    /// @param size   The tape's length in bytes.
    /// @return m3_success, a tape of the 16-byte prefix alone included;
    ///         m3_errorInvalid for a null world, a negative size, one this
    ///         target cannot address, or null data with a positive size;
    ///         m3_errorVersion, m3_errorFormat or m3_errorCapacity as above,
    ///         which count no misuse; m3_errorBusy from host code the world is
    ///         running. The invalid and busy refusals count one misuse but a
    ///         null world's. A replay is not recorded into a running journal,
    ///         like a restore: stop a journal before replaying.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M3_NODISCARD M3_API m3Result m3World_ReplayJournal(m3World* world, const void* data,
                                                       int64_t size);

#ifdef __cplusplus
}
#endif

#endif // MAUL3D_WORLD_H
