<h1 align="center">Maul3D</h1>

<p align="center"><b>A 3D physics engine that can run time backward.</b><br>
Same inputs, same bits, on every platform and at every thread count.<br>
Written in C. No dependencies. MIT.</p>

<p align="center">
<a href="https://github.com/Rawframe-Project/maul3d/actions/workflows/ci.yml"><img src="https://github.com/Rawframe-Project/maul3d/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
<a href="https://github.com/Rawframe-Project/maul3d/releases"><img src="https://img.shields.io/github/v/release/Rawframe-Project/maul3d?color=ff7a1a" alt="Release"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/Rawframe-Project/maul3d?color=565d65" alt="License: MIT"></a>
<a href="https://scorecard.dev/viewer/?uri=github.com/Rawframe-Project/maul3d"><img src="https://api.scorecard.dev/projects/github.com/Rawframe-Project/maul3d/badge" alt="OpenSSF Scorecard"></a>
</p>

<p align="center"><img src="docs/media/collapse.webp" width="100%" alt="A steel wrecking ball swings into a four-storey concrete frame. Columns snap, floors fold and the building comes down in dust. Then time runs backward and it stands again."></p>

<p align="center"><a href="docs/user/getting-started.md">Get started</a> · <a href="docs/user/samples.md">Samples</a> · <a href="https://rawframe-project.github.io/maul3d/">Documentation</a> · <a href="https://rawframe-project.github.io/maul3d/api.html">API reference</a></p>

A 38 ton steel ball, a concrete frame, 3,200 pieces of concrete and brick. Maul3D computed every movement and saved a snapshot at every tick, then ran time backward by restoring them. The program decides which columns crack, and when, and puts the pieces in their place. STATE is a hash of the world, and every restored one matches the original. The clips on this page are such runs, made with 1.14.3 and rendered in Blender, which adds the dust and the steel bars.

## What one millimeter does

<img src="docs/media/same-bits.webp" width="100%" alt="Three copies of a brick chimney are hit by a steel ball. The first two, on one thread and on eight, break identically. In the third, where one brick started a millimeter to the side, the bricks turn orange as they leave the path.">

Three worlds, the same ball. The first runs on one thread and the second on eight: every brick lands in the same place, and the two hashes agree at every tick. In the third, one brick started 1 mm to the side. A brick turns orange when it leaves the path it took in the first world.

Physics is that sensitive, so two machines agree only if every bit agrees. In Maul3D it does. Players can send inputs instead of positions, a bug report can be a recording, and a server can check a result by running it again.

## More than falling bricks

<img src="docs/media/wall.webp" width="100%" alt="Four charges blow round holes through a thick concrete wall. Rubble flies toward the camera, dust spreads, and steel bars show in the holes.">

**Destruction.** Voxel walls that explosions carve. What is cut loose is reported, ready to fall.

<table>
<tr>
<td width="50%"><img src="docs/media/truck.webp" width="100%" alt="A six-wheel truck drives over rubble, jumps off a concrete ramp and lands on a stack of crates."><br><b>Vehicles.</b> Suspension, tire grip, engine and gearbox, for cars, trucks and tanks.</td>
<td width="50%"><img src="docs/media/dummies.webp" width="100%" alt="Eight crash test dummies tumble down a wide concrete stair."><br><b>Joints.</b> Twelve types, from hinges to pulleys, with limits, motors and springs.</td>
</tr>
</table>

**Soft bodies and water.** Cloth, ropes and jelly that carry rigid bodies and blow in the wind, and water that lifts and drags.

All of it rolls back: a snapshot holds the voxels, the vehicles, the cloth and the water too.

## Multiplayer without sending positions

<img src="docs/media/lockstep.svg" width="100%" alt="Lockstep: two players send each other only their inputs, a few bytes a tick. Each machine steps its own world, and both worlds reach the same hash.">

When a late input proves a guess wrong, the world goes back and tries again:

```c
int64_t written = 0;
bool ok = m3World_Snapshot(world, buffer, size, &written) == m3_success;

// ... a few predicted steps, then the other player's real input arrives ...

ok = ok && m3World_Restore(world, buffer, written) == m3_success; // back to that tick, bit for bit
ok = ok && m3World_Step(world, 1.0f / 60.0f, 4) == m3_success;    // forward again, with the right input
```

[Snapshots and rollback](docs/user/snapshots-and-rollback.md) has the whole loop, and [the journal](docs/user/journal-and-replays.md) records a session into one file that replays and verifies itself. The `m3replay` tool finds the first frame where two runs differ.

## Quick start

You need CMake 3.22 and a C23 compiler: GCC 14, Clang 19 or newer, Apple Clang, or `clang-cl` on Windows. Your own code can be C17 or C++17, built with any compiler, MSVC included.

```sh
git clone https://github.com/Rawframe-Project/maul3d.git
cd maul3d
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cmake --install build --prefix /path/to/prefix
```

On Windows, add `-T ClangCL` to the first `cmake` line and `--config Release` to the other two. Visual Studio needs its component "C++ Clang tools for Windows" for that.

On Ubuntu 24.04, whose default compiler is older, add `-DCMAKE_C_COMPILER=gcc-14` to the first `cmake` line. Then, in your project:

```cmake
find_package(maul3d REQUIRED CONFIG)
target_link_libraries(game PRIVATE maul3d::maul3d)
```

`pkg-config maul3d` works too. Start with [a first world](docs/user/getting-started.md#a-first-world).

**Platforms:** Linux, Windows, macOS and WebAssembly, on x64, 32-bit x86, arm64 and wasm32. x64 builds use AVX2; `-DMAUL3D_SIMD=scalar` builds for older processors, with the same results.

**Other languages:** [C# and Godot](docs/user/bindings.md) bindings are in `bindings/`.

**Testbed:** configure with `-DMAUL3D_BUILD_TESTBED=ON` for fourteen interactive scenes. Hold <kbd>R</kbd> and time runs backward.

## How fast is it?

The [performance page](docs/internals/performance.md) measures the engine beside Jolt 5.7.0 on the same scenes, on one thread and on several. It says where each of the two is ahead, how it was measured, and which targets are still open.

## Maul3D or Jolt?

[Jolt Physics](https://github.com/jrouwe/JoltPhysics/tree/v5.7.0) is excellent, and the engine Maul3D measures itself against. Jolt can be deterministic too; in Maul3D every build is, and they all agree.

| Choose Maul3D if you need | Choose Jolt if you need |
|---|---|
| Exact snapshots, rollback and replays as the core of the design | An engine proven in shipped games |
| Voxel destruction inside the same rollback | A fuller vehicle model, with wheel inertia and tire slip curves, or a build for iOS and Android |
| A plain C API that any language can call | A C++ API with a large community |

## What is inside

- **Shapes**: spheres, capsules, cylinders, convex hulls, triangle meshes, height fields, planes, voxel chunks and compounds.
- **Solver**: soft steps, warm starting, SIMD. Parallel work runs on your own task system, so the engine starts no threads.
- **Character controller**: stairs, slopes, moving platforms, pushing and crouching.
- **Queries and events**: ray, sphere, capsule, box and hull casts, overlaps, and contact, sensor, hit and joint break events.
- **Large worlds**: positions are 64-bit, so a world stays exact far from the origin.
- **Careful with input**: a bad argument, snapshot or recording is refused with a reason and changes nothing.

## Stable API

Maul3D is at 1.x and stays there: a program that builds against one release builds against every later one. The [changelog](CHANGELOG.md) says when a release changes simulation results. Snapshots and recordings are read within the minor version that wrote them, so a game keeps assets across an upgrade, not saved worlds.

## Learn more

[Getting started](docs/user/getting-started.md) · [Destruction](docs/user/destruction.md) · [Vehicles](docs/user/vehicles.md) · [Soft bodies](docs/user/soft-bodies.md) · [Joints](docs/user/joints.md) · [How determinism works](docs/internals/determinism.md) · [All pages](docs/README.md)

Making a 2D game? [Maul2D](https://github.com/Rawframe-Project/maul2d) keeps the same promise in 2D, with the same names and rules, and both link into one program.

## Contributing

Bug reports and questions are welcome. Pull requests are accepted for issues a maintainer has approved; see [CONTRIBUTING.md](https://github.com/Rawframe-Project/.github/blob/main/CONTRIBUTING.md). Maul3D is developed with AI coding agents, directed and reviewed by its maintainers; outside contributions follow the [AI policy](https://github.com/Rawframe-Project/.github/blob/main/AI_POLICY.md).

## License

Maul3D is under the [MIT license](LICENSE). Its rigid body solver, contacts, joints and continuous collision began as a port of Erin Catto's [Box2D](https://github.com/erincatto/box2d) and [Box3D](https://github.com/erincatto/box3d) and still follow them, under the MIT license too ([Box3D's](LICENSES/MIT-box3d.txt), [Box2D's](LICENSES/MIT-box2d.txt)). Each such file says at its top what is theirs and what is ours, and [the overview](docs/internals/overview.md#where-the-code-comes-from) lists them. The rest is our own, much of it after [published work](docs/internals/references.md).

If you pass the library on, as source or inside a program, pass on `LICENSE` and both texts in [LICENSES/](LICENSES) with it. An installed package has all three in `share/licenses/maul3d/`. The testbed is built on [raylib](https://github.com/raysan5/raylib).
