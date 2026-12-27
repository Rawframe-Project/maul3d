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

Maul3D hands its host at most twelve tasks a step, one after the other: three of the search for pairs, the narrow phase, where the bodies begin, four of the preparation of the contacts (which can be the edge of a level floor, a second look at those, the rows, and packing them into lanes), the solver's substeps as one task whose pieces work through its stages together, which bodies moved fast, and the bounds of those that moved. What changes the tree, or moves a body for a moment, stays on the calling thread, and does only what the workers have marked. The stages are the passes over the bodies, the joints in waves that share no dynamic body, the contacts by color, a look at which shapes the soft bodies may reach, and the soft bodies themselves, which one thread works through. It once handed over a few hundred, one a color and stage of each substep. On Jolt's pool, which wakes a sleeping thread for each job, those made a step slower with workers than without them. With `M3_POOL=jolt`, Maul3D on Jolt's pool at eight threads took 31.7 ms a `stack` step, 27.5 ms a `ragdolls` step and 15.7 ms a `sleep` step with the many tasks. With twelve it takes 3.9, 3.8 and 4.3 ms, about twice what it takes on the spinning pool. With the five of 1.14.0 it took 3.8, 3.4 and 4.9 ms in the same run: on a pool like that the last seven tasks help `sleep`, do nothing for `stack` and make `ragdolls` slower. Beside Jolt in the same runs Maul3D is there about as fast for `stack` (0.95 and 1.02 times its time in two rounds) and slower for `ragdolls` (1.73 and 1.65) and `sleep` (2.85 and 2.91). So what the table for eight threads below calls met holds for a host whose workers spin.

## Where the targets stand

Measured on the code of 1.14.1, on an AMD Ryzen 9 9950X (32 logical CPUs) under WSL2 (Linux 6.6), with the `linux-differential` preset (Clang 20, Release).

Instructions are the calling thread's user instructions from the kernel's counter on one thread. The load does not change them, so they are the measure of work. Times are the best of three runs and move with the load, so take the ratios, whose two sides ran in turn, before the times. The four scenes that step were timed in two rounds by turns with 1.14.0, at a load average between 1.7 and 3.9, while other programs on the desktop kept about four CPUs busy. The tables hold the second. In the first the ratio was 0.79 for `stack`, 1.69 for `ragdolls`, 1.76 for `sleep` and 0.46 for `vehicles` on one thread, and 0.47, 0.94, 1.54 and 0.33 on eight. 1.14.0 in the same rounds was at 0.87, 2.23, 1.97 and 0.69 on one thread, and at 0.67, 1.09, 2.60 and 0.50 on eight. On eight that is 4 to 6 % lower than on the calmer machine that 1.14.0's own table came from, for all but `vehicles`, so take those ratios as that much too good. The queries are those of 1.14.0, as nothing they do has changed since. They were timed in four runs at a load average between 4 and 6; their ratio was 1.00 to 1.30 for `rays` and 0.80 to 1.05 for `sphere casts`, and the table holds the middle. A ratio is Maul3D's over Jolt's, so above 1 is slower.

### One thread

| Scene | Maul3D instructions | Jolt instructions | Ratio | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|---|---|---|
| `stack`, a step | 71,463,987 | 54,380,531 | 1.31 | 4.6 ms | 5.8 ms | 0.79 | met |
| `ragdolls`, a step | 61,887,058 | 25,788,912 | 2.40 | 5.1 ms | 3.0 ms | 1.69 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep`, a step | 80,707,846 | 29,704,125 | 2.72 | 6.3 ms | 3.7 ms | 1.70 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 1,982,653 | 3,008,338 | 0.66 | 127 µs | 280 µs | 0.45 | met |
| `rays`, a ray | 2,902 | 2,301 | 1.26 | 0.5 µs | 0.5 µs | 1.04 | not met ([#467](https://github.com/Rawframe-Project/maul3d/issues/467)) |
| `sphere casts`, a cast | 9,061 | 6,920 | 1.31 | 0.9 µs | 0.9 µs | 1.01 | not met ([#468](https://github.com/Rawframe-Project/maul3d/issues/468)) |

### Eight threads

| Scene | Maul3D time | Jolt time | Ratio | Target |
|---|---|---|---|---|
| `stack`, a step | 1.8 ms | 3.6 ms | 0.50 | met |
| `ragdolls`, a step | 1.8 ms | 2.1 ms | 0.84 | met, narrowly |
| `sleep`, a step | 2.3 ms | 1.4 ms | 1.62 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles`, a step | 156 µs | 434 µs | 0.36 | met |

Queries run on the calling thread in both engines, so they have no row here.

### 1.14.3 and now, on x86

The tables above are of 1.14.1. This one has Maul3D's time a step over Jolt's on the same Ryzen, the middle of six rounds, 1.14.3 and this code by turns, at a load average of 5 from other programs on the desktop. So it says how the two compare, and less about the last few percent.

| Scene | 1 thread, 1.14.3 | now | 8 threads, 1.14.3 | now | Target |
|---|---|---|---|---|---|
| `stack` | 0.70 | 0.70 | 0.58 | 0.58 | met |
| `ragdolls` | 1.14 | 1.19 | 0.89 | 0.91 | met on eight, not on one ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep` | 1.48 | 1.20 | 1.83 | 1.51 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles` | 0.47 | 0.47 | 0.35 | 0.36 | met |

### On a Mac

Maul3D's time a step over Jolt's on an M5 Pro, the middle of four rounds, 1.14.3 and this code by turns.

| Scene | 1 thread, 1.14.3 | now | 8 threads, 1.14.3 | now | Target |
|---|---|---|---|---|---|
| `stack` | 0.95 | 0.96 | 0.73 | 0.72 | met |
| `ragdolls` | 1.23 | 1.27 | 1.08 | 1.10 | not met ([#465](https://github.com/Rawframe-Project/maul3d/issues/465)) |
| `sleep` | 1.60 | 1.27 | 2.15 | 1.83 | not met ([#466](https://github.com/Rawframe-Project/maul3d/issues/466)) |
| `vehicles` | 0.35 | 0.36 | 0.34 | 0.34 | met |

## The sanity columns

The differential prints each side's state at the end of a run, so that a fast side cannot be one that skipped the work.

- **`stack`:** 1,240 boxes stay awake on both sides, at a mean height of 7.77 m in Maul3D and 7.75 m in Jolt, so both pyramids stand.
- **`ragdolls`:** 1,590 of the 1,600 bodies are awake at the end on both sides, at mean heights of 0.30 m and 0.27 m.
- **`sleep`:** 324 bodies are still awake in Maul3D at the end and 376 in Jolt, at mean heights of 1.35 m and 1.30 m.
- **`vehicles`:** the chassis ride at a mean height of 0.88 m in Maul3D and 0.84 m in Jolt.
- **Queries:** all 20,000 rays and all 20,000 casts hit on both sides. The mean fractions are 0.834 against 0.835 for the rays and 0.805 against 0.802 for the casts.

A run with workers reaches the same values on both sides as a run on one thread.

## What stands and what slides

A heap that does not come to rest costs more than any search for contacts, so it counts how bodies land. Two drops, at 60 steps a second, each engine at its own settings and friction 0.6:

- **Towers:** four boxes of 0.6 to 1 m over each other, 1.5 m apart, each up to 10 cm off the middle. 3,456 of them: turned by 0, 17, 45 and 90 degrees, and made from the bottom up, from the top down and shuffled. A tower stands if all four lie at their height after 8 s.
- **Flat falls:** a cube of 1 m, a plank and a pillar of 0.5 by 2 m, 360 times each, from 0.1 to 3.3 m and turned about the vertical. The number is how far each has slid from where it fell, on average.

| | towers that stand | cube | plank | pillar |
|---|---:|---:|---:|---:|
| Maul3D 1.14.2, 4 substeps | 2,085 | 6.9 mm | 4.3 mm | 7.9 mm |
| Maul3D now, 4 substeps | 2,736 | 0.1 mm | 0.2 mm | 0.1 mm |
| Maul3D now, 8 substeps | 2,798 | | | |
| Jolt, 1 collision step | 1,213 | 0.0 mm | 0.0 mm | 6.2 mm |
| Jolt, 2 collision steps | 3,184 | 0.0 mm | 0.0 mm | 5.0 mm |
| Box3D at `8441b4a0`, 4 substeps | 3,023 | 6.4 mm | 5.0 mm | 9.3 mm |

The time is compared at one collision step of Jolt. With two, more towers stand there than here, and more do in Box3D too. No pillar falls over in any of them.

Small and fast cubes, 60 flat falls each onto a box, how far they slid on average, and in brackets how many of the 60 fell over:

| | 5 cm, 5 m/s | 5 cm, 10 m/s | 5 cm, 20 m/s | 10 cm, 5 m/s | 10 cm, 10 m/s | 10 cm, 20 m/s | 50 cm, 5 m/s | 50 cm, 10 m/s | 50 cm, 20 m/s |
|---|---|---|---|---|---|---|---|---|---|
| Maul3D 1.14.3 | 6.5 mm | 13.3 mm | 104 mm (59) | 6.0 mm | 15.7 mm | 121 mm (56) | 6.7 mm | 13.3 mm | 36.6 mm |
| Maul3D now | 0.1 mm | 0.2 mm | 0.0 mm | 0.1 mm | 0.2 mm | 0.0 mm | 0.1 mm | 0.2 mm | 0.7 mm |
| Maul3D now, on a plane | 0.1 mm | 0.2 mm | 0.0 mm | 0.1 mm | 0.2 mm | 0.0 mm | 0.4 mm | 0.2 mm | 0.0 mm |
| Maul3D now, on a mesh | 0.1 mm | 0.1 mm | 0.0 mm | 0.2 mm | 0.2 mm | 0.2 mm | 6.0 mm | 5.7 mm | 5.3 mm |
| Jolt, 1 collision step | 0.0 mm | 0.1 mm | 0.2 mm (13) | 0.0 mm | 0.1 mm | 0.2 mm | 0.0 mm | 0.1 mm | 0.2 mm |
| Jolt, 2 collision steps | 0.0 mm | 0.0 mm | 0.1 mm | 0.0 mm | 0.0 mm | 0.1 mm | 0.0 mm | 0.0 mm | 0.1 mm |
| Box3D, 4 substeps | 9.2 mm | 5.4 mm | 5.1 mm | 7.2 mm | 22.3 mm | 24.7 mm | 6.8 mm | 17.4 mm | 57.4 mm |

On a mesh a crate gets no contact before it is 2 cm away, so a larger one still slides there: 1.14.3 had 9.1, 16.8 and 60.8 mm for the cube of 50 cm.

The same cube of 50 cm, tilted by 2 degrees as it comes down, how far it slides on average and how many of 60 fall over. On a mesh most of the old fault is still there ([#673](https://github.com/Rawframe-Project/maul3d/issues/673)):

| | plane, 10 m/s | plane, 20 m/s | box, 10 m/s | box, 20 m/s | mesh, 10 m/s | mesh, 20 m/s |
|---|---|---|---|---|---|---|
| Maul3D 1.14.3 | 1.42 m (27) | 7.13 m (35) | 0.87 m (19) | 5.71 m (27) | 0.33 m (7) | 1.44 m (23) |
| Maul3D now | 0.09 m (3) | 0.16 m (2) | 0.11 m (2) | 0.25 m (1) | 0.38 m (8) | 1.40 m (18) |
