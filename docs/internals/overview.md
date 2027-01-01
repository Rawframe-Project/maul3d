# Overview

Maul3D simulates rigid bodies, joints, characters, vehicles, soft bodies, voxel destruction and water in a world that snapshots, restores and replays to the bit on every platform it supports. It follows the family rules in [maul-conventions.md](maul-conventions.md); this page states what the library's domain adds and how the parts fit.

## Library profile

- **Determinism:** bit-exact on every platform, compiler, build type, SIMD backend and worker count, whatever floating-point setting the host's threads run in. It covers the simulation state, snapshots, journal tapes, replay containers, `m3World_Hash`, the event streams, the counters and every reader. Only `m3World_GetProfile`'s wall-clock times are exempt. [determinism.md](determinism.md) explains how the tests hold it.
- **Threads:** the library starts none. The step hands its parallel work to the host's task system through the world def's `enqueueTask` and `finishTask`; without them the work runs on the caller's thread.
- **Owner objects:** the world, `m3World*`, created by `m3CreateWorld` from a root def that carries `M3_ABI_VERSION`. Bodies, shapes, joints, characters, vehicles, soft bodies and water volumes are objects of a world, named by typed ids.
- **Memory:** a world takes its pools and its step scratch from the allocator in its def when it is created, so a step never allocates. A shape create takes its broadphase entry and any content it holds (a hull, a mesh, a height field, a voxel chunk and its surface), and a destroy gives them back, but for the memory of a hull slot and the surface tree of a voxel slot, which stay for the next one. `m3World_Restore` takes the scratch its checks need and the content it brings in, `m3World_ReplayJournal` the copy it backs out to, and `m3World_RebuildBroadphase` its scratch; each frees what the call alone used before it returns. The functions without a world (`m3SolveMover`, `m3ClipMoverVelocity`, the replay codec in `replay.h`) never allocate.
- **Data formats:** three state formats, the snapshot, the journal tape and the replay container, and no asset format. None is read across 1.y, but that 1.13 opens a snapshot of 1.12.1: a release of another minor version refuses one by its `M3_ABI_VERSION` with `m3_errorVersion`, and a release that changed what a step computes refuses an earlier snapshot by its solver revision. A host keeps its own game state, not snapshots, tapes or containers, across an upgrade. [state-formats.md](state-formats.md) has the layouts.
- **Platform dependencies:** none beyond the C standard library; the `<math.h>` functions it may call are the correctly rounded ones in `tools/libm-allowed.txt`. The testbed, which is not part of the library, uses raylib.

## The public API

The API is the twelve headers in `include/maul3d/`: `base.h`, `core_math.h`, `body.h`, `shape.h`, `joint.h`, `character.h`, `vehicle.h`, `softbody.h`, `world.h`, `draw.h`, `replay.h`, and `maul3d.h`, which includes the other eleven. Nothing else is: not `src/`, and not `test/helpers.h`, the samples, the testbed, the bench or the tools in `tools/`, which use the API as any program does. From 1.0.0 all twelve keep the family's promise ([maul-conventions.md](maul-conventions.md)): a program that builds against 1.y builds against any later 1.z and means the same. Every def starts from its `m3Default...Def`, so a field a minor release adds to a def takes a default that keeps what the program asked for before.

The structs the library fills for the program to read follow one more rule:

- **Which.** The diagnostics (`m3Profile`, `m3Counters`, `m3MemoryUsage`), the event streams (`m3ContactEvents`, `m3SensorEvents`, `m3FragmentEvents`, `m3BodyEvents`, `m3JointEvents`) and the events they hold, `m3ContactData`, `m3SubmergedPart`, `m3BodyDiff`, the replay codec's `m3JournalInfo` and `m3ReplayView`, and the query and mover results (`m3CastHit`, `m3MoverPlane`, `m3MoverMove`, `m3WorldAabb`).
- **Layout.** Each keeps its layout within a minor version. A minor release may add a field at the end of one, and no 1.x release moves, removes or renames a field. A program reads them by field name, never by a size or an offset of its own. A program built against another minor version's headers is refused at `m3CreateWorld` by `M3_ABI_VERSION`.
- **Values.** A field keeps its meaning across 1.x. The value it holds for a given world may change, as any result may (an event's approach speed, a counter, a hash): in a minor release as a `feat`, or in a patch release as a `fix` that corrects it to what the documentation already promised, and the changelog says what changes ([release.md](../operations/release.md)). `m3Profile`'s times are wall-clock and differ from run to run.

`m3DebugDraw` goes the other way: the program fills it and the world reads it. A minor release may add a callback or a switch at its end. A program starts from a zeroed one (`m3DebugDraw draw = {0};`), so a field it does not know stays off, as a null callback skips its primitive.

### The bindings

- **C#.** `bindings/csharp/Maul3D.cs` ships with every release and mirrors the C API: the same names in C# case, the same struct layouts, the same results. It is under the same promise as the headers. It binds a part of the API and grows only when the C API does, by the same additive rules; a name it binds is never removed or renamed in 1.x. `tools/check_bindings.py` checks it against the headers, its `AbiVersion` included.
- **Godot.** `bindings/godot/` is a starter kit for a GDExtension. It follows Godot's own versions, which this project does not control, so it is outside the promise: a release may change it in any way, and [bindings](../user/bindings.md) says what it covers.

## Ids and misuse

A correct program never uses an id after destroying its object, so a stale id is misuse: it counts one in `m3Counters.misuseCount`, a getter returns the value its header gives for one (zero, or the identity for a rotation), a setter changes nothing, and a call with a status returns `m3_errorStale`. A destroy is such a call: destroying a stale id returns `m3_errorStale` and counts one misuse. Destroying a body takes its shapes, its joints and a vehicle whose chassis it is with it, so their ids are stale after. Joints also break on their own, and every break is reported in the joint event stream, so a program that reads its events never holds a broken joint's id unknowingly.

Untrusted bytes are not misuse. A snapshot, tape or container that fails its checks, and a value a tape operation refuses while it replays, return `m3_errorFormat`, or `m3_errorVersion` for bytes another release wrote, and count nothing.

A refusal counts one misuse only for an argument a correct program never passes: a null pointer, the null id or an id of the wrong kind, a NaN, a value outside its documented domain, a value past a published bound. A refusal a correct program can meet because of the world's state counts nothing, whatever its status: a full pool, an allocator that refuses, and an `m3_errorLimit` the world's masses, levers or surfaces decide rather than the argument. [The introspection section](../user/queries-and-events.md#introspection) lists every case.

## Host code

The world calls host code in four places: the task hooks during a step, the pre-solve callback while the step prepares contacts, the debug draw callbacks during `m3World_Draw`, and the allocator. While it runs, a count on the world is raised, and every writer checks it first: it counts one misuse and changes nothing, and a writer with a status also returns `m3_errorBusy`. Readers stay open, so a draw callback can ask the world about what it draws. `m3DestroyWorld` is a writer like the rest, so host code cannot destroy the world it runs in. The count is atomic because several readers may draw on separate threads at once. The allocator, the task hooks and the debug draw callbacks run in the thread's own floating-point setting, and the pre-solve callback in the library's, since its answer decides contacts.

## A step

`m3World_Step` checks its arguments and returns a status when it refuses, records the step when a journal is running, and runs the step with the host-code count raised:

1. **Vehicles.** The suspension impulses land first, so the narrowphase and the solver see the sprung chassis the way they see gravity.
2. **Collide.** Moved shapes update the broadphase tree, which rebuilds itself balanced once as many leaves have changed since its last rebuild as it holds (its wear is state), the pair table is rebuilt in key order (a full table, and a full buffer of the cold pairs between sleeping and static shapes, keep the lowest keys and count the rest in `pairsDropped`), and every pair's manifold is computed again: one for two convex shapes, and one for each direction, up to four, where one shape is a mesh, a height field or a voxel chunk. The first stays in the pair table and the others go, in pair order, into a table of their own (`further.c`). A direction takes in all that pushes within 8 degrees of its deepest contact. Two hulls, or a hull and a plane, that come together by more than 2 cm in the step are looked for as far as they come, up to 25 cm, and get the whole contact they will have if they truly touch at the time they meet (`contact_meet.c`). But a pair whose two bodies have sat still (static, or asleep) at one pose through two passes since anything about them changed keeps its manifold: a rebuild would give the same bits, and builds with assertions check that it does. Once a step has kept every pair of which neither body can move, the next ones do not look at those until something about one changes, so a step's work follows what moves and not what the world holds: it goes through the bodies that can move (`moving.h`) and the pairs that have one, both in the usual order. Neither list is state. A world just restored has none and looks at everything, with the same result; `test_at_rest` holds the two against each other. Begin and end events are emitted from the difference.
3. **Prepare.** Sleeping islands touched by awake ones wake; contacts and joints are prepared, contacts graph-colored into blocks for the SIMD lanes, ball joints and hinges of a wave with the same limits gathered in eights for them, and the water field is built for the bodies that move.
4. **Solve.** In each substep: forces in, the warm start, the biased pass that pushes overlap and joint error out (joints first, so contacts see their result), integration, then the unbiased relax pass. A contact that lands, one of several points that did not push yet and all close in, first pushes its points alike and then one by one, so that a body that falls flat is not turned by the first of them. A contact of an uneven body that turns far in the step takes its inertia anew in every substep (`contact_mass.c`). Soft bodies then solve their particles in the same substep and push bodies as they go (`softbody_push.c`). The contacts and joints of the pushed bodies answer at once, and the particles push again, a few rounds (`softbody_answer.c`). After the substeps: restitution, the impulses stored for the next warm start, the wind, and the break check.
5. **Continuous.** Fast bodies sweep against the shapes they can touch, and one that would tunnel stops at its time of impact. Bullets come last, when every other body is where it ends, and one that flies free goes along with what it meets (`bullets.c`). That ends the moves, and the boxes in the broadphase tree follow the bodies, so every query after the step finds them where they are. Whatever else moves a body or changes its shapes renews the boxes itself (`m3RefreshBodyProxies`).
6. **Sleep.** Each island accounts its members' rest time; one that has rested long enough sleeps whole and stays bit-frozen until something wakes it.
7. **Events and characters.** Body move events are emitted, and characters ride the bodies they stand on.

## How the parts fit

`tools/modules.txt` declares which module may include which, and `tools/check_modules.py` keeps the graph one-way.

- **World and state:** `world.c` (creation, settings), `state_table.c` (every array of the state, how many it holds and what is checked in it), `world_state.c` (the walks over it: allocate, write, land), `state_check.c` (its checks on a restore), `world_hash.c`, `world_stats.c` (counters, memory, profile), `world_events.c`, `misuse.c` (refusals and host code), `allocator.c` (the one file that reaches `malloc`), `step_scratch.c`.
- **Objects:** `body*.c`, `shape*.c`, `joint*.c` (one file per joint type, the creates in `joint_create.c` and the run-time parameters in `*_params.c`), `character.c`, `vehicle*.c`, `softbody*.c`, `water.c`, `submerged.c` (the part of a shape below a plane), `voxel*.c` and `destruction.c` (edits, fracture and explosions).
- **Collision:** `dynamic_tree.c` and `broad_phase.c`, `pair_search.c` (the pairs of a step), `key_sort.c`, `narrowphase.c`, `contact_update.c` (every pair of a step), `kept_contact.c` (contacts of hulls that go on over steps), `further.c` (the manifolds of a pair after its first), `hull_sat.c` (two hulls), `manifold*.c`, `triangle_contact.c`, `distance.c`, `hull.c` and `quickhull.c`, `mesh_bvh.c`, `continuous.c`, `bullets.c` (the sweeps against what moves) and `fast_bodies.c` (which bodies are swept, and which left their boxes).
- **Solver:** `solver.c` (the step's order), `contact_prepare.c`, `contact_mass.c`, `contact_ahead.c` (the direction two bodies will meet in), `contact_seams.c` (edges level with the floor), `contact_solver.c`, `contact_kernel.c` (the SIMD lanes), `joint_solver.c`, `joint_order.c` (the waves, and the eights within them), `joint_lanes.c` (eight joints at once, with the bits of one by one), `joint_row.c`, `island.c`, `integrate.c`, `rigid_flow.c`, `parallel.c` (the task hooks).
- **Queries:** `query*.c`, `raycast.c`, `shape_cast.c`, `mover.c` (with `mover_plane.c`, the plane of one shape, `mover_exit.c`, the way out of what a mover is in, and `mover_solve.c`, the move that the planes leave), `draw.c`.
- **Recording:** `snapshot*.c` (the walk, and how an incoming snapshot's arrays fit together), `journal.c`, `journal_replay*.c`, `replay.c` (the container), `diff.c` (`m3World_Compare`), `state_prefix.c`, and `format_layout.c`, which pins every recorded struct's layout. See [state-formats.md](state-formats.md).
- **Family files:** `cpu.c`, `fpenv.c`, `hash.c` and `simd.h` in `src/`, with the shared CMake, tools and test files, synced from the organization's `.github` repository by `family_sync.py` and never edited here.

## Assertions

`M3_ASSERT` (`src/core.h`) checks internal invariants only: it traps in builds without `NDEBUG` and compiles out of Release. Caller input is validated and refused with a status in every build.

## Where the code comes from

The first Maul3D, of July 2026, was a port of Box3D, with a solver from Maul2D's port of Box2D. In September 2026 most of it was written anew, with other data structures and in places other algorithms, but these files still take the same steps and are altered versions of theirs. Each opens with all copyright lines, with the years of the file it follows, and with what is theirs and what is ours.

| Part | Files in `src/` | What follows Box3D |
|---|---|---|
| Solver | `solver.c`, `solver_math.c`, `solver_math.h`, `integrate.c` | the order of a substep and the soft constraint (Box2D too), and how forces and damping go in |
| Contacts | `contact_constraint.h`, `contact_prepare.c`, `contact_mass.c`, `contact_solver.c`, `contact_kernel.c`, `contact_kernel.h`, and the manifold in `world_internal.h` | the rows, their order and their limits, and what a manifold holds |
| Settings | `world.h` | the values a world starts with |
| Joints | `joint_solver.c`, `joint_row.c` and `joint_lanes.c` with their headers, `joint_spherical.c`, `joint_revolute.c`, `joint_prismatic.c`, `joint_weld.c`, `joint_wheel.c`, `joint_distance.c`, `joint_motor.c`, `joint_parallel.c`, `joint_pulley.c` | which rows a joint has, and how a spring, a motor and a limit work; the pulley's rope row is Box2D 2.4's |
| Collision | `manifold.c`, `hull_sat.c`, `triangle_contact.c`, `triangle_contact.h`, `manifold_mesh.c`, `mesh_weld.c`, `mesh_dense.c`, `kept_contact.c`, and the half edges in `hull.c` | the order of the tests, which contact wins, and which contacts of a mesh count, and keeping a contact over steps |
| Distance, sweeps and rays | `distance.c`, `distance.h`, `continuous.c`, `raycast.c`, and a body's extents in `shape_mass.c` | what the queries take and return, which bodies sweep, and rays at spheres and hulls |
| Others | `dynamic_tree.c`, `dynamic_tree.h`, `island.c`, `destruction.c` | where a new leaf goes, when a body rests, the push of a blast |

The definitions and the names of the public interface also follow Box2D's and Box3D's. Both are under the MIT license: `LICENSES/MIT-box3d.txt` and `LICENSES/MIT-box2d.txt`.

The rest is this library's own code, much of it written from [published work](references.md): the hull builder, GJK, the time of impact, the free rotation, vehicles, characters, soft bodies, voxels, water, rays at the other shapes, shape casts, and all of recording, rollback and replay. `softbody_contact.c` has one function printed in a book, which it names. Each function was compared with those of Jolt Physics 5.7.0, Bullet, PhysX, ReactPhysics3D, qhull, libccd, qu3e, Rapier and Parry, and nothing of theirs was found.

Whoever passes the library on, as source or inside a program, passes on `LICENSE` and both texts with it. `cmake --install` puts all three in `share/licenses/maul3d/`, and the package test checks that they are there.
