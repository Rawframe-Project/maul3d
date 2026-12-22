# Maul3D

A deterministic 3D physics engine for games in C: rigid bodies, joints, characters, vehicles, soft bodies, voxel destruction and water, in a world that snapshots, restores and replays to the bit. [overview.md](docs/internals/overview.md) explains how the parts fit, and [maul-conventions.md](docs/internals/maul-conventions.md) has the Maul family's rules. Tests, documentation and pull requests follow the [repository standard](https://github.com/Rawframe-Project/.github/blob/main/docs/repository-standard.md).

It never compromises on:

1. **Same bits everywhere,** on every platform, compiler, build type, SIMD backend and worker count.
2. **Exact rollback and replay.** A restore continues exactly as the original run; a journal replays onto the same bits, or is refused and changes nothing.
3. **Hostile input.** Every argument, snapshot, tape and container is refused with a status in every build, before anything changes. A restored world holds only values the API could have built.
4. **Fixed memory.** A world takes its memory when it is created; the step never allocates.

## Commands

```sh
tools/check.sh quick            # what the pre-push hook runs; builds nothing
tools/check.sh changed          # adds the asan preset for the tests the change reaches
tools/check.sh pr               # what the pull request check runs; full goes further
cmake --preset linux-clang-20-asan && cmake --build --preset linux-clang-20-asan
ctest --preset linux-clang-20-asan -L joints   # one suite: test/test_<label>.c
```

CI is the full check: before a push, run the tests the change reaches, not a whole tier. A change to the step also runs the `linux-gcc-14-bench` preset, whose golden lines CI checks only on `main`. [development.md](docs/operations/development.md) says how to regenerate the golden values.

## What to know before a change

- **A moved line in `test/hashes.txt` is a determinism bug** until the pull request says which change moved it and why, and the scalar and AVX2 builds agree. [release.md](docs/operations/release.md) says which release may carry one and when `M3_SOLVER_REV` rises.
- **Order.** Every pass walks slots in ascending order, pairs stay sorted by key, ties break to the lower index, freed slots are reused first in, first out. Parallel work writes only per-item slots.
- **State.** A new array a world owns goes into the table in `src/world_state.c` with its check, and into `src/world_hash.c` when the step reads it. Otherwise rollback or the hash silently breaks.
- **Restore and replay** hold a value to the same rule as the setter or create that makes it, unused slots included. A new setter rule goes into both in the same pull request.
- **Floating point.** No contraction; fused multiply-add only through `src/simd.h`, and min, max and abs through `m3MinF`, `m3MaxF` and `m3AbsF`.
- **Formats.** A change of bytes raises `M3_SNAPSHOT_VERSION`, `M3_JOURNAL_VERSION` or `M3_REPLAY_VERSION`; changing a struct `src/format_layout.c` pins is one. Every public writer records itself in the journal after its checks pass.
- **Misuse and getters.** A stale id counts one misuse; untrusted bytes and refusals the world's state decides count none. Refuse through `src/misuse.h`. A null world reads null values and counts nothing. [overview.md](docs/internals/overview.md) has the full contract.
- **Bindings.** A changed signature or struct changes the C# and Godot bindings in the same pull request.
- **Shared family files.** A file that also exists under `maul/files/` in the organization's `.github` repository, or that `maul/libraries.txt` there names for this library, is synced from it. Change it there first.

## Testing

- A promised output is pinned by a golden scene in `test/test_golden.c`; extend one before adding one.
- Determinism is tested with twins: the same calls in two worlds (serial and on tasks, recorded and replayed, rolled back and not) reach the same `m3World_Hash`.
- A new check in restore or replay gets a forged snapshot or tape one value past the bound, refused with the world unchanged, next to the value at the bound, accepted.
- A new getter with a setter joins the value oracle in `test/fuzz_oracle.h`.

## Pull requests

Scopes: `world`, `body`, `shape`, `collision`, `solver`, `joint`, `vehicle`, `character`, `softbody`, `voxel`, `water`, `query`, `event`, `snapshot`, `journal`, `replay`, `simd`, `draw`, `bindings`, `tools`, `testbed`, `samples`, `bench`, `build`, `family`.

A change of results names the golden lines it moves and why. A change to the snapshot, tape or container bytes names the version it raises.
