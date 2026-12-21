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

Maul3D hands its host two tasks a step: the narrow phase, and the solver's substeps as one task whose pieces work through its stages together. It once handed over a few hundred, one a color and stage of each substep. On Jolt's pool, which wakes a sleeping thread for each job, those made a step slower with workers than without them. With `M3_POOL=jolt`, Maul3D on Jolt's pool at eight threads now takes 4.8 ms a `stack` step, 9.1 ms a `ragdolls` step and 6.9 ms a `sleep` step, against 31.7, 27.5 and 15.7 ms with the many tasks, about what it takes on the spinning pool.

## Where the targets stand

Measured on `main` at 1.4.1, on an AMD Ryzen 9 9950X (32 logical CPUs) under WSL2 (Linux 6.6), with the `linux-differential` preset (Clang 20, Release). The machine was shared, at a load average of 9 to 25. On one thread, `stack`, `ragdolls`, `sleep` and the queries were measured again since, each with the last change to it.

Instructions are the calling thread's user instructions from the kernel's counter on one thread. The load does not change them, so they are the measure of work. Times are the best of three runs and move with the load. A ratio is Maul3D's over Jolt's, so above 1 is slower.

### One thread

| Scene | Maul3D instructions | Jolt instructions | Ratio | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|---|---|---|
| `stack`, a step | 151,315,973 | 54,385,944 | 2.78 | 12.3 ms | 8.9 ms | 1.38 | not met ([#464](https://github.com/Rawframe-Project/maul3d/issues/464)) |
| `ragdolls`, a step | 84,326,856 | 25,791,484 | 3.27 | 11.6 ms | 5.6 ms | 2.09 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 132,603,046 | 29,706,262 | 4.46 | 14.7 ms | 6.0 ms | 2.45 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 2,644,839 | 3,011,489 | 0.88 | 215 µs | 281 µs | 0.77 | met |
| `rays`, a ray | 2,891 | 2,301 | 1.26 | 0.5 µs | 0.4 µs | 1.25 | not met ([#467](https://github.com/Rawframe-Project/maul3d/issues/467)) |
| `sphere casts`, a cast | 9,215 | 6,920 | 1.33 | 1.0 µs | 1.0 µs | 0.97 | not met ([#468](https://github.com/Rawframe-Project/maul3d/issues/468)) |

### Eight threads

| Scene | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|
| `stack`, a step | 4.75 ms | 4.41 ms | 1.08 | not met ([#464](https://github.com/Rawframe-Project/maul3d/issues/464)) |
| `ragdolls`, a step | 9.5 ms | 2.4 ms | 3.92 | not met: Maul3D gains a tenth from workers here ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 6.7 ms | 1.6 ms | 4.34 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 288 µs | 572 µs | 0.50 | met |

Queries run on the calling thread in both engines, so they have no row here.

## The sanity columns

The differential prints each side's state at the end of a run, so that a fast side cannot be one that skipped the work.

- **`stack`:** 1,240 boxes stay awake on both sides, at a mean height of 7.77 m in Maul3D and 7.75 m in Jolt, so both pyramids stand.
- **`ragdolls`:** 1,590 of the 1,600 bodies are awake at the end on both sides, at mean heights of 0.28 m in Maul3D and 0.27 m in Jolt.
- **`sleep`:** 672 bodies are still awake in Maul3D at the end and 376 in Jolt.
- **`vehicles`:** the chassis ride at a mean height of 0.88 m in Maul3D and 0.84 m in Jolt.
- **Queries:** all 20,000 rays and all 20,000 casts hit on both sides. The mean fractions are 0.834 against 0.835 for the rays and 0.806 against 0.802 for the casts.

A run with workers reaches the same values on both sides as a run on one thread.
