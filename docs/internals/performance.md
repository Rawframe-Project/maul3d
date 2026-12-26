# Performance

Maul3D is held to one speed target: it is no slower than Jolt Physics at the same work. Jolt is the fastest open rigid-body engine for games, and the one a game would otherwise choose. The target is measured, never asserted, by the Jolt differential, `tools/jolt_differential.cc`. It builds the same scenes in both engines and times them on the same machine; [development.md](../operations/development.md#the-jolt-differential) says how to run it. A target not met links the issue that pursues it.

## What is compared

Both sides build the same bodies, shapes, sizes, densities (1,000 kg/m³), friction (0.6) and gravity, and step at 60 Hz. Each runs at its own default solver settings:

- Maul3D runs four substeps a step, with its continuous phase on.
- Jolt runs one collision step with ten velocity and two position iterations, its bodies at discrete motion quality.

Jolt 5.7.0 is pinned at commit cf16769 and built as a game ships it: Release, link-time optimized, with AVX2 and FMA, without its profiler, debug renderer or asserts. Jolt is single precision and not cross-platform deterministic in this build. Maul3D keeps positions in double and the same bits on every platform, and that cost is part of what it is measured with.

| Scene | The work |
|---|---|
| `stack` | Jolt's own PyramidScene: 1,240 boxes of 2 m in a pyramid 15 high on a static box, none sleeping, 300 steps. |
| `ragdolls` | 160 ragdolls of 10 bodies and 9 joints falling in a heap, 600 steps. Each has cone sockets at the neck, shoulders and hips, and limited hinges at the elbows and knees: Maul3D's spherical and revolute joints, Jolt's swing-twist and hinge constraints. A joint's two bodies never collide: Maul3D's joints keep them apart by default, and each Jolt doll has a group filter for its jointed pairs. |
| `sleep` | 10,000 boxes of three sizes, dropped in short towers onto a floor, settling to sleep over 900 steps. |
| `vehicles` | 100 four-wheeled raycast cars with an engine, a gearbox and a differential, driving in circles, 600 steps. Maul3D runs its vehicle with the default drivetrain; Jolt runs its `WheeledVehicleController` with a ray tester. Jolt's model does more: wheel inertia, tire slip curves and an engine with inertia. |
| `rays` | 20,000 closest-hit rays, 35 m straight down into the settled boxes of `sleep`. |
| `sphere casts` | 20,000 closest-hit casts of a 0.3 m sphere along the same lines. |

With workers, each engine runs on the pool its tasks suit:

- Jolt runs on its own `JobSystemThreadPool`.
- Maul3D runs on a pool of spinning workers behind its task hooks.

Two hulls that hardly move, or a hull on a plane, keep their contact from step to step and are not tested anew: the method is Box3D's [contact recycling](https://github.com/erincatto/box3d), the rules are in `src/kept_contact.c`. Jolt keeps its contacts too, by a cache of its own.

Maul3D hands its host at most twelve tasks a step, one after the other: three of the search for pairs, the narrow phase, where the bodies begin, four of the preparation of the contacts (which can be the edge of a level floor, a second look at those, the rows, and packing them into lanes), the solver's substeps as one task whose pieces work through its stages together, which bodies moved fast, and the bounds of those that moved. What changes the tree, or moves a body for a moment, stays on the calling thread, and does only what the workers have marked. The stages are the passes over the bodies, the joints in waves that share no dynamic body, and the contacts by color. It once handed over a few hundred, one a color and stage of each substep. On Jolt's pool, which wakes a sleeping thread for each job, those made a step slower with workers than without them. With `M3_POOL=jolt`, Maul3D on Jolt's pool at eight threads now takes 4.0 ms a `stack` step, 3.3 ms a `ragdolls` step and 5.2 ms a `sleep` step, against 31.7, 27.5 and 15.7 ms with the many tasks, about what it takes on the spinning pool.

## Where the targets stand

Measured on 1.14.0, on an AMD Ryzen 9 9950X (32 logical CPUs) under WSL2 (Linux 6.6), with the `linux-differential` preset (Clang 20, Release).

Instructions are the calling thread's user instructions from the kernel's counter on one thread. The load does not change them, so they are the measure of work. Times are the best of three runs and move with the load, so take the ratios, whose two sides ran in turn, before the times. The four scenes that step were timed in four rounds, three at the head of [#638](https://github.com/Rawframe-Project/maul3d/pull/638) and one at the final code, between which no step of theirs changed. The tables hold the last one, at a load average between 1.7 and 4.6. In the middle of the four the ratio is 0.87 for `stack`, 2.19 for `ragdolls`, 2.01 for `sleep` and 0.70 for `vehicles` on one thread, and 0.70, 1.16, 2.76 and 0.50 on eight. The queries were timed in four runs at a load average between 4 and 6; their ratio was 1.00 to 1.30 for `rays` and 0.80 to 1.05 for `sphere casts`, and the table holds the middle. A ratio is Maul3D's over Jolt's, so above 1 is slower.

### One thread

| Scene | Maul3D instructions | Jolt instructions | Ratio | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|---|---|---|
| `stack`, a step | 77,542,991 | 54,382,167 | 1.43 | 4.6 ms | 5.2 ms | 0.87 | met |
| `ragdolls`, a step | 78,599,614 | 25,788,990 | 3.05 | 6.0 ms | 2.8 ms | 2.18 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 89,598,159 | 29,704,243 | 3.02 | 6.2 ms | 3.1 ms | 2.00 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 2,494,479 | 3,008,337 | 0.83 | 181 µs | 263 µs | 0.69 | met |
| `rays`, a ray | 2,902 | 2,301 | 1.26 | 0.5 µs | 0.5 µs | 1.04 | not met ([#467](https://github.com/Rawframe-Project/maul3d/issues/467)) |
| `sphere casts`, a cast | 9,061 | 6,920 | 1.31 | 0.9 µs | 0.9 µs | 1.01 | not met ([#468](https://github.com/Rawframe-Project/maul3d/issues/468)) |

### Eight threads

| Scene | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|
| `stack`, a step | 2.04 ms | 2.79 ms | 0.73 | met |
| `ragdolls`, a step | 2.0 ms | 1.5 ms | 1.32 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 2.9 ms | 1.0 ms | 2.91 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 194 µs | 388 µs | 0.50 | met |

Queries run on the calling thread in both engines, so they have no row here.

## The sanity columns

The differential prints each side's state at the end of a run, so that a fast side cannot be one that skipped the work.

- **`stack`:** 1,240 boxes stay awake on both sides, at a mean height of 7.77 m in Maul3D and 7.75 m in Jolt, so both pyramids stand.
- **`ragdolls`:** 1,590 of the 1,600 bodies are awake at the end on both sides, at mean heights of 0.30 m and 0.27 m.
- **`sleep`:** 38 bodies are still awake in Maul3D at the end and 376 in Jolt.
- **`vehicles`:** the chassis ride at a mean height of 0.88 m in Maul3D and 0.84 m in Jolt.
- **Queries:** all 20,000 rays and all 20,000 casts hit on both sides. The mean fractions are 0.834 against 0.835 for the rays and 0.805 against 0.802 for the casts.

A run with workers reaches the same values on both sides as a run on one thread.
