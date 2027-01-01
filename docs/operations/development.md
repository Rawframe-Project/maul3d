# Development

How to build, test and change maul3d as a maintainer. Building and using
it as a library is in the [README](../../README.md) and
[getting started](../user/getting-started.md).

## Toolchain

The organization's CI image, `ghcr.io/rawframe-project/ci-cpp`, has
everything below; CI runs every Linux job in it, pinned by digest. On
another machine:

- CMake and Ninja.
- GCC 14 or newer, or Clang 19 or newer, with the sanitizer runtimes:
  `cmake/CompilerFlags.cmake` refuses older ones, which cannot build
  C23, such as a system's default GCC 13. The presets use `gcc-14` and
  `clang-20`, and the checks `clang-tidy-20`.
- `clang-format` at the version the CI image pins; another version
  formats differently.
- Python 3 for the checks, and `python3-markdown` for the documentation
  site.
- 32-bit libraries for the `linux-i686-*` presets.
- Optional: Emscripten for the `wasm-node` preset.

## Build options

| Option | Effect |
|---|---|
| `MAUL3D_WERROR` | Warnings as errors, as CI builds. |
| `MAUL3D_SANITIZE` | AddressSanitizer and UBSan. |
| `MAUL3D_TSAN` | ThreadSanitizer. |
| `MAUL3D_COVERAGE` | gcov instrumentation. |
| `MAUL3D_SIMD=scalar` | The scalar kernels on any CPU; results are the same bits as AVX2 and NEON. |
| `MAUL3D_BUILD_SHARED` | A shared library instead of a static one. |
| `MAUL3D_TEST_PACKAGE` | The package test: installs the build and builds `samples/minimal` against it. |
| `MAUL3D_FUZZ` | The libFuzzer targets (Clang only). |
| `MAUL3D_BUILD_TESTBED` | The interactive testbed, which fetches raylib. |
| `MAUL3D_DIFFERENTIAL` | The Jolt differential, which fetches Jolt Physics at its pinned release (the `linux-differential` preset). |

`MAUL3D_BUILD_TESTS`, `_SAMPLES`, `_BENCH`, `_TOOLS` and `MAUL3D_INSTALL`
are on when maul3d is the top-level project. `M3_ASSERT` is live in every
build without `NDEBUG` and traps with `__builtin_trap`, so a debugger or a
core dump stops at the failing check; Release builds compile it out
without evaluating the condition.

## Presets and running one test

Every CI cell is a CMake preset in `CMakePresets.json`: a configure, a
build and a test preset of the same name, built in `out/<preset>`.
`linux-clang-20-asan` is a Debug build at `-O1` on the scalar backend with the
sanitizers and the assertions on, which CI runs in three parts,
`linux-clang-20-asan-slow`, `linux-clang-20-asan-long` and
`linux-clang-20-asan-rest`;
`linux-clang-20-tsan` is a Debug build with ThreadSanitizer;
`linux-shared` builds the shared library with the package test;
`linux-i686-gcc-14` and `linux-i686-clang-20` build for 32-bit x86. Each
suite is one executable and one CTest test, labeled with its name:

```sh
cmake --preset linux-clang-20-asan
cmake --build --preset linux-clang-20-asan
ctest --preset linux-clang-20-asan -L joints
./out/linux-clang-20-asan/test_joints
```

On the shared development machine, run full builds through the
workspace's heavy-job wrapper. ThreadSanitizer does not start inside the
CI image there unless the container runs with
`--security-opt seccomp=unconfined`; run the TSan preset on the host.

## Tests

Each suite is `test/test_<label>.c`, registered with `maul_add_test` in
`test/CMakeLists.txt`. Most test through the public headers; a suite
marked `WHITEBOX` includes `src/` and reaches internal symbols, so the
shared build leaves it out. `test/helpers.h` wraps the calls the suites
build scenes with; a test about why a call refuses calls the public
function and checks its status. `test_guide.c` runs the C snippets of
`docs/user/` as written.

## Golden values

`test/hashes.txt` pins the golden scenes of `test/test_golden.c`, the
warm start scenes of `test/test_warmhold.c` and the benchmark scenes of
`test/test_bench.c`; CMake compiles each line in, and a malformed or
repeated line fails the configure. A scene that lands elsewhere fails
and prints the line it got. When a change moves results on purpose,
regenerate every line from a Release build of each, and say in the pull
request which lines moved and why:

```sh
(out/linux-gcc-14/test_golden; out/linux-gcc-14/test_warmhold;
 out/linux-gcc-14-bench/test_bench) | grep -E '^M3_[A-Z0-9_]+_HASH=' > test/hashes.txt
```

A moved line is a change of result, which [release](release.md) says how
to title and when it bumps `M3_SOLVER_REV`. A line that moves
unexpectedly is a determinism bug until proven otherwise: compare the
scalar and AVX2 builds first, since a value only one backend gives points
at a kernel.

## Benchmarks

`bench/scenes.c` holds the benchmark scenes. `maul3d_bench [steps]`
(300 steps by default) times them and prints one `M3_BENCH` line each:
`pyramid`, `hulljam`, `meshfield`, `meshgrand`, `jointrig`, `vehiclerig`,
`ragdolls`, `voxfort`, `cityblock` with its three phases, the snapshot
and restore of `scale5k.rollback`, `smoke10k` and `softfield`. The
timings are never a check;
`test_bench`, labeled `bench`, checks their hashes, in Release builds
without sanitizers only. A change meant to affect speed gives before and
after numbers from one machine in its pull request.

## The Jolt differential

`tools/jolt_differential.cc` builds the same scenes in Maul3D and in Jolt
Physics at the release `CMakeLists.txt` pins, and times both sides on the
same machine: a pyramid of 1,240 boxes, 160 ragdolls, 10,000 boxes
settling to sleep, 100 cars, and 20,000 rays and sphere casts into the
settled boxes. Each engine runs at its default solver settings. With
workers, Jolt runs on its own `JobSystemThreadPool`, and Maul3D on a pool
of spinning workers behind its task hooks. With `M3_POOL=jolt` in the
environment, Maul3D runs on a `JobSystemThreadPool` too, one job a thread
for each of its tasks. Jolt is built as a game ships it, without its
profiler, debug renderer or asserts.

```sh
cmake --preset linux-differential
cmake --build --preset linux-differential
out/linux-differential/jolt_differential 1 3   # one thread, best of three
out/linux-differential/jolt_differential 8 3   # eight threads
out/linux-differential/jolt_differential 1 3 queries
out/linux-differential/jolt_differential 1 1 sleep 60   # 60 steps, for a profile
M3_POOL=jolt out/linux-differential/jolt_differential 8 3   # Maul3D on Jolt's pool
```

It prints one Markdown row a scene: microseconds a step (or a query) on
each side and their ratio, the user instructions the calling thread
retired, from the kernel's counter on Linux, and a sanity column for
each side (the awake bodies or hits, and the bodies' mean height or the
mean hit fraction), which should be close between the two.
Instructions do not move with the machine's load, so the single-threaded
count is the measure of work; with workers the count misses the workers'
share. [performance.md](../internals/performance.md) holds the targets
and where they stand. The CI job `differential` compiles it on every
change; nothing runs it there.

## The ground search

`tools/ground_search` puts some 122,000 random bodies on ground of many
makes and asks of each whether it lies where it has to and goes as it
should: over the seams of tiles, beside belts, and on voxel floors, in
pits and in whole ground. On rough ground it asks whether every step's
snapshot restores, and whether a step brings a slow body deeper into the
ground than it was. Movers that are sunk in floors, stairs, walls and corners,
or pressed by a lift, a ceiling or a door, have to come out at the nearest side
and go on. A test of one scene does not see a rule that is
wrong for one pose in a thousand. The head of `tools/ground_search.c` says
what each group varies, and what none asks yet.

What is right has to be known without the library: a level floor, a pit's
bottom. Where it is not, as for a ball that runs against a true step or lands, the
group builds the same ground once more without what it asks about, there the
seam, and holds the body against its twin.

```sh
out/linux-gcc-14/ground_search list
out/linux-gcc-14/ground_search crossing       # one group, its ten worst bodies
out/linux-gcc-14/ground_search crossing 7     # with another seed
out/linux-gcc-14/ground_search crossing 7 restore  # every step through a snapshot
out/linux-gcc-14/ground_search crossing check tools/ground-search.txt
out/linux-gcc-14/ground_search crossing measure  # its line for that file
```

Each group prints its faults, bodies that are not where or how they should
be, and its harms, those that a player sees at once: through the ground,
or pulled by a belt they do not touch. A seed gives the same scenes on
every run and with every compiler; between platforms the C library's sine
can move them a little.

With `restore`, every step is snapshot and restored into a second world. The
program stops where that world refuses the bytes, writes others, or steps on
to another hash. The group
`rough` always does this, on ground where contacts turn most, and CI runs it
with the others. Run the rest so when a change touches what a step leaves in
its contacts or what restore checks: CI does not.

`tools/ground-search.txt` holds for each group what it finds on `main`: the
faults and harms of seed 1, and the mean and the standard deviation of
thirty seeds. The CI job `ground-search` runs all groups against it:

- **On a change of the code** with seed 1, whose bodies are always the same.
  A count that is not the file's, higher or lower, fails: measure the
  group's line anew and say in the pull request why it moved.
- **Every night** with eight new seeds. Its log names the group and the seed
  that fail, and `ground_search <group> <seed>` runs them again. It fails above the
  mean plus four deviations and one more, so another seed alone hardly ever
  turns it red, and what no seed brought is not allowed at all.

Run them before a pull request that changes the contacts, the sweep or the
solver.

## The laws of physics

A golden value tells that a result has changed, not that it is wrong.
`tools/laws` asks the engine what physics says: how a body falls, slides,
rolls and bounces, how long a pendulum takes, that momentum stays and energy
does not grow, nor in a hit of the thinnest rod at the speed of a bullet, what
a tower, a chain or a raft does at rest, that no shot goes through the ground,
and that what falls in a heap stays out of each other and comes to rest. Most laws are asked
over sizes from 2 cm to 50 m,
over step rates and substeps, and a thousand kilometers from the origin. A
tolerance stands beside its law in the source with the reason for it. A scene
that goes wrong counts as a miss: a step that is refused, a body at no number,
a ball that never lands.

```sh
out/linux-gcc-14/laws list
out/linux-gcc-14/laws pendulum still          # two laws, every miss a fault
out/linux-gcc-14/laws check tools/laws.txt    # all, against what is known
```

`tools/laws.txt` holds a line for each case that is known to be wrong on
`main`, under its reason and its issue. The `ground-search` job checks the
laws against it on every change and every night, in a few seconds. A new miss
or a worse one fails, and so does a case that is right again or misses by less
than half of its line: a change that mends it takes its line down, or puts in
the new one that the tool prints. A change that makes a result worse is a finding;
its number does not go up in the file without a reason in the pull request.

## Finding where two runs part

A hash that differs between two cells, two machines or two builds is
found with the replay tools, built in `out/<preset>/` with the tools:

- `m3replay record <out.m3j>` records the built-in demo as a replay
  container, `info` describes one, and `verify` replays one and checks
  its final hash.
- `m3replay diff <a.m3j> <b.m3j>` finds the first step where two
  sessions' hashes part, by bisection, checks that the step before
  agrees, and lists the bodies that differ there, worst first.
- `m3replay seek <file> <N>` and `play <file> <A> <B>` scrub one.
- `m3lockstep` runs the rollback recipe: a peer that predicts and rolls
  back against one that steps only on confirmed inputs. It checks their
  hashes at every checkpoint and exits nonzero when they differ.

A host's own session becomes a container with `m3EncodeReplay`
([the journal](../user/journal-and-replays.md)). Write one on each side,
then `diff` the two files.

## Reproducing a fuzz finding

A finding in CI prints only a report: the target, the kind of each
finding and the sanitizer's error. Fuzz the target locally until it finds
the same fault; `tools/fuzz_target.sh` keeps each finding in
`out/fuzz-crashes/<target>/` and the log in `out/fuzz-logs/`:

```sh
cmake -B out/fuzz -G Ninja -DCMAKE_C_COMPILER=clang-20 -DMAUL3D_FUZZ=ON -DMAUL3D_BUILD_TESTS=OFF
cmake --build out/fuzz
out/fuzz/fuzz_seeds out/seeds
tools/fuzz_target.sh out/fuzz/fuzz_snapshot -max_total_time=300 out/corpus/fuzz_snapshot out/seeds/fuzz_snapshot
```

A crash a fuzzer finds becomes a test in the suite of its module, with
the smallest input that still fails or the scene it reduces to.

## Shared family files

These files are synced from the canonical copies in the organization's
`.github` repository (`maul/family_sync.py --write maul3d`), and the
release gate checks that they match: `.clang-format`, `.clang-tidy`,
`.editorconfig`, `.gitattributes`, `.gitignore`, `bench/CMakeLists.txt`,
the modules in `cmake/`, `docs/internals/maul-conventions.md`,
`test/test_harness.h`, `test/test_fenv.h`, `test/test_fpenv.c`,
`src/cpu.c`, `src/cpu.h`, `src/hash.c`, `src/simd.h`, `src/fpenv.c`,
`src/fpenv.h`, the checks and scripts in `tools/` (`build_docs.py`,
`check_docs.py`, `check_exports.py`, `check_float_env.py`,
`check_guide.py`, `check_lengths.py`, `check_modules.py`,
`check_source.py`, `check_test_hygiene.py`, `fuzz_target.sh`,
`gen_api.py`, `run_quarantine.sh`, `tidy_filter.sh`) and the fixtures in
`tools/test_hygiene/`. Change the canonical copy first, then sync it and
move the workflow pins to the same tag.
