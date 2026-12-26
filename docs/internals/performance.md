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

Maul3D shares a step in at most twelve rounds, one after the other: three of the search for pairs, the narrow phase, where the bodies begin, four of the preparation of the contacts (which can be the edge of a level floor, a second look at those, the rows, and packing them into lanes), the solver's substeps as one round whose pieces work through its stages together, which bodies moved fast, and the bounds of those that moved. What changes the tree, or moves a body for a moment, stays on the calling thread, and does only what the workers have marked. The stages are the passes over the bodies, the joints in waves that share no dynamic body, and the contacts by color.

The first round calls the host's threads by a task, and they stay for the rounds that follow soon (`src/parallel.c`). Box2D and Box3D do that for the stages of their solver; the narrow phase and the tree are tasks of their own there. A gap between two rounds that took longer than two calls in the step before sends the threads home, and the next round calls them again. It matters for a pool that wakes a sleeping thread for each task, as Jolt's does. With `M3_POOL=jolt`, Maul3D runs on Jolt's pool. On eight threads, a task for each round against threads that stay, in the middle of three rounds by turns with Jolt (the machine is that of the tables below):

| Scene on Jolt's pool | A task for each round | Its ratio to Jolt | Threads that stay | Its ratio to Jolt |
|---|---|---|---|---|
| `stack`, a step | 3.6 ms | 1.01 | 2.2 ms | 0.63 |
| `ragdolls`, a step | 3.6 ms | 1.72 | 2.3 ms | 1.08 |
| `sleep`, a step | 3.9 ms | 2.79 | 2.7 ms | 1.96 |

So on such a pool `ragdolls` and `sleep` are still slower than Jolt. On a Mac with an M5 Pro, where a wake takes about 10 µs and not 125, the ratios moved from 0.75, 1.33 and 2.42 to 0.74, 1.26 and 2.30.

A thread that waits costs processor time. This is a pool that sleeps between tasks, stepping a heap of boxes sixty times a second, with the processor time of all threads for one step (the middle of three rounds):

| Boxes, workers | x86: step | x86: processor time | Mac: step | Mac: processor time |
|---|---|---|---|---|
| 512, 3 | 0.63 to 0.42 ms | 1.21 to 1.28 ms | 0.70 to 0.66 ms | 1.75 to 2.01 ms |
| 512, 7 | 0.96 to 0.52 ms | 2.17 to 2.42 ms | 0.69 to 0.62 ms | 2.29 to 2.75 ms |
| 2,048, 3 | 1.85 to 0.89 ms | 3.68 to 3.32 ms | 1.97 to 1.87 ms | 5.98 to 6.27 ms |
| 2,048, 7 | 2.77 to 0.86 ms | 6.79 to 5.38 ms | 1.78 to 1.62 ms | 6.84 to 7.64 ms |

On x86 the threads that stay cost 6 and 12 % more in the small heap and 10 and 21 % less in the large one. On the Mac they always cost more, 5 to 20 %, for a step that is 5 to 10 % shorter. Fewer workers cost less in every row, so a host that counts its battery more than its frame time gives fewer. No phone was measured.

## Where the targets stand

Measured on the code after 1.14.1 whose threads stay between rounds, on an AMD Ryzen 9 9950X (32 logical CPUs) under WSL2 (Linux 6.6), with the `linux-differential` preset (Clang 20, Release).

Instructions are the calling thread's user instructions from the kernel's counter on one thread, counted on 1.14.1: nothing that one thread does has changed since. The load does not change them, so they are the measure of work. A time is the best of three runs, and `stack`, `ragdolls` and `sleep` show the middle of three rounds at a load average between 0.9 and 3.6, while other programs on the desktop kept about three CPUs busy. Times move with the load, so take the ratios, whose two sides ran in turn, before the times. `vehicles` is from 1.14.1, and the queries are from 1.14.0, as nothing they do has changed; they were timed in four runs at a load average between 4 and 6, their ratio was 1.00 to 1.30 for `rays` and 0.80 to 1.05 for `sphere casts`, and the table holds the middle. A ratio is Maul3D's over Jolt's, so above 1 is slower.

### One thread

| Scene | Maul3D instructions | Jolt instructions | Ratio | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|---|---|---|
| `stack`, a step | 71,463,987 | 54,380,531 | 1.31 | 4.5 ms | 5.6 ms | 0.80 | met |
| `ragdolls`, a step | 61,887,058 | 25,788,912 | 2.40 | 4.9 ms | 3.0 ms | 1.66 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 80,707,846 | 29,704,125 | 2.72 | 6.1 ms | 3.6 ms | 1.71 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 1,982,653 | 3,008,338 | 0.66 | 127 µs | 280 µs | 0.45 | met |
| `rays`, a ray | 2,902 | 2,301 | 1.26 | 0.5 µs | 0.5 µs | 1.04 | not met ([#467](https://github.com/Rawframe-Project/maul3d/issues/467)) |
| `sphere casts`, a cast | 9,061 | 6,920 | 1.31 | 0.9 µs | 0.9 µs | 1.01 | not met ([#468](https://github.com/Rawframe-Project/maul3d/issues/468)) |

### Eight threads

| Scene | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|
| `stack`, a step | 1.8 ms | 3.5 ms | 0.53 | met |
| `ragdolls`, a step | 1.9 ms | 2.0 ms | 0.90 | met, narrowly |
| `sleep`, a step | 2.3 ms | 1.4 ms | 1.66 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 156 µs | 434 µs | 0.36 | met |

These workers spin between tasks. In three other rounds of the same day 1.14.1 was at 0.97 to 1.07 for `ragdolls`, so take that one as level. Queries run on the calling thread in both engines, so they have no row here.

On a Mac with an M5 Pro the ratio in the middle of three rounds is 1.01 for `stack`, 1.69 for `ragdolls`, 1.72 for `sleep` and 0.35 for `vehicles` on one thread, and 0.75, 1.26, 2.32 and 0.34 on eight. So the ragdolls are not met there.

## The sanity columns

The differential prints each side's state at the end of a run, so that a fast side cannot be one that skipped the work.

- **`stack`:** 1,240 boxes stay awake on both sides, at a mean height of 7.77 m in Maul3D and 7.75 m in Jolt, so both pyramids stand.
- **`ragdolls`:** 1,590 of the 1,600 bodies are awake at the end on both sides, at mean heights of 0.30 m and 0.27 m.
- **`sleep`:** 38 bodies are still awake in Maul3D at the end and 376 in Jolt.
- **`vehicles`:** the chassis ride at a mean height of 0.88 m in Maul3D and 0.84 m in Jolt.
- **Queries:** all 20,000 rays and all 20,000 casts hit on both sides. The mean fractions are 0.834 against 0.835 for the rays and 0.805 against 0.802 for the casts.

A run with workers reaches the same values on both sides as a run on one thread.
