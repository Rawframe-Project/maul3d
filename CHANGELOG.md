# Changelog

All notable changes to this project are recorded here. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and
the project uses [Semantic Versioning](https://semver.org/). Before
1.0.0, any minor release could change the API, the ABI and the
snapshot and journal formats. From 1.0.0 every 1.x release keeps the
API, and an entry says what each changed result changes.

## [1.19.0](https://github.com/Rawframe-Project/maul3d/compare/v1.18.1...v1.19.0) (2027-01-01)

A game can say what a character that it moves itself collides with, so a door it ignores, the mesh
of a lake or its own body no longer decides the way out. A slider leaves its bodies turned as they
are, and worlds full of falling boxes step faster.

**Update all players of a session together.** 1.19.0 refuses the snapshots, journal tapes and
replay containers of 1.18 with `m3_errorVersion`. A game that keeps snapshots as saves meets that
too: build the world anew from what the game itself knows, and save again. Code that used 1.18
compiles as before; build the game and its bindings against the new headers.

**If you came from 1.17 and leave planes out after `m3World_CollideMover`**, for a character's own
body, a door it ignores or the mesh of a lake, move to the new call with this release. In 1.18.0
and 1.18.1 what you leave out afterwards can take the slope under the character away.

### Added

- **`m3World_CollideMoverFiltered` and `m3World_CastMoverFiltered`** take an `m3QueryFilter`, as the
  other queries do. What it does not see gives no plane, shapes no way out and stops no cast, as if
  it were not there. Put the mover's own body in a category that the filter leaves out, or the
  mover counts as stuck in it. With a filter, a moving body that the mover is deep in lets it out
  as a static one does: a door at its nearest side, and a lift does not push it up through itself.
  The planes give the whole way at once, which can be a meter for a mover that a platform presses
  into a ceiling; the guide says how to show that as a walk. A hundred standing characters take 37 %
  fewer instructions than with 1.17.2 and planes left out afterwards, a hundred that walk 36 %.
  ([#779](https://github.com/Rawframe-Project/maul3d/issues/779),
  [#788](https://github.com/Rawframe-Project/maul3d/pull/788))

### Changed

- **Bodies that move fast find their neighbors with less work.** A body's box in the tree reaches
  ahead along its speed now, and less to all other sides. No body moves otherwise for it. A step of
  50 towers that fall over takes 17 % fewer instructions, one of 5,000 falling boxes 5 %. A level
  ray across many falling bodies pays for it, as their boxes are longer. An engine that uses Maul3D
  counted both in its own scenes, in instructions against 1.18.1:

  | Scene | Step | A level ray | Both together |
  |---|---:|---:|---:|
  | 2,000 tossed boxes, 256 rays a step | −16 % | +17 % | −14 % |
  | 5,000 falling boxes, 1,000 rays a step | −26 % | +7 % | −22 % |

  In four games with 16 to 48 bots the whole program changed by −1.4 to +0.4 %. With the debug
  drawing of the tree you see the longer boxes, and `m3Counters.treeHeight` can differ.
  ([#782](https://github.com/Rawframe-Project/maul3d/pull/782))
- **Two boxes are looked at along their axes first**, which tells most pairs that are near but
  apart. The contacts are the same to the bit. A step of falling boxes takes 11 % fewer
  instructions, one of 50 falling towers 3 %. Boxes made as hulls of their corners gain as well.
  ([#783](https://github.com/Rawframe-Project/maul3d/pull/783))

### Fixed

- **A slider turned its bodies in the first step** when they were turned against each other about
  its axis, and so did a generic joint that holds the turn about its axis. Two boxes, one turned by
  120 degrees, had 14 times their energy after one step. Such a joint keeps the turn that the bodies
  have when you make it, so worlds with one step to other results than before. Hinges keep the
  angle they have: the guide says now where it is zero.
  ([#759](https://github.com/Rawframe-Project/maul3d/issues/759),
  [#787](https://github.com/Rawframe-Project/maul3d/pull/787))

### Known

- **A capsule that slides over the seams of a level floor can rarely leave its way**, as in 1.17 and
  1.18. In our search over 2.4 million balls and capsules, 1.17.2 and 1.19.0 have the same seven:
  three are lifted by 3 to 5 mm at more than 8 m/s, two go 3 % aside, and two are turned back or
  away at about 2 m/s. All seven lie flat.
  ([#789](https://github.com/Rawframe-Project/maul3d/issues/789))

## [1.18.1](https://github.com/Rawframe-Project/maul3d/compare/v1.18.0...v1.18.1) (2027-01-01)

A character that a game moves itself has its floor again on slopes. Update from 1.18.0 if you call
`m3World_CollideMover` for a mover that has a body of its own in the world. A mover that is inside
something that moves gets other planes than in 1.18.0, see below. Nothing else changes: snapshots,
journal tapes and replay containers of 1.18.0 are read, and every world steps to the same bits.

### Fixed

- **A mover lost its floor when it had a body of its own.** 1.18.0 leads a mover that overlaps
  something out by one way, and `m3World_CollideMover` gives the planes of that way. The
  character's own body, which the game leaves out after the call, decided the way too. On a slope
  it led out of that body sideways, and the floor gave no plane. Now only static bodies shape the
  way, together. Each shape of a kinematic or a dynamic body gives its own plane, as in 1.17, so a
  game may leave those of its character out and the others stay right.
  ([#779](https://github.com/Rawframe-Project/maul3d/issues/779),
  [#780](https://github.com/Rawframe-Project/maul3d/pull/780))

  Two answers of 1.18.0 go back to those of 1.17.2 with it:
  - A mover whose middle line is inside a moving box is pushed straight up, not out at the nearest
    side: in a door, or under a lift that has come down past its middle. One that is only pressed
    from outside is pushed as before. Meet a fast door or lift with `m3World_CastMover`, so that the
    mover does not get that deep.
  - A mover that is sunk by more than its radius into a moving platform of many boxes may be pushed
    from one box into the next: 735 of some 40,000 in our search, where 1.18.0 had none.

  A static shape that a game leaves out after the call still shapes the way. A call that takes a
  filter is to come.

## [1.18.0](https://github.com/Rawframe-Project/maul3d/compare/v1.17.2...v1.18.0) (2027-01-01)

Boxes that fall in heaps stay out of each other, a thin body that hits something comes away with
the spin it should have, and a ray aimed at the line between two boxes of a floor hits the floor.
A full table of contact pairs keeps what touches, and a character that a game moves itself is led
out of walls and floors by one way instead of several.

**Update all players of a session together.** 1.18.0 refuses the snapshots, journal tapes and
replay containers of 1.17 with `m3_errorVersion`. A game that keeps snapshots as saves meets that
too: build the world anew from what the game itself knows, and save again. Code that used 1.17
compiles as before. `m3Counters` has a new field at its end, so build the game and its bindings
against the new headers.

### Added

- **`m3Counters.touchingDropped`** counts the contact pairs that were dropped in steps whose table
  was full of pairs that touch or reach ground. That is when bodies sink into each other, and when
  to raise `m3WorldDef.pairCapacity`; `pairsDropped` also counts pairs that were only near.
  ([#769](https://github.com/Rawframe-Project/maul3d/pull/769))

### Fixed

- **A rod or a blade that struck a rough wall could come off it with up to a million times its
  energy**, in every release so far. Of 240 throws of a rod of 1 m, 2 cm thick, at 15 to 40 m/s,
  53 ended with more than twice the energy they had. A needle that turned on ice lost up to a
  third of its turn within a second. An impulse now meets a body's inertia as the body has turned
  within the step, and not as the step began: on ice a needle keeps all of its turn. What is left:
  a blade that the strike itself sets tumbling, and a rod 500 times as long as it is thick, can
  still gain up to 0.9 times their energy.
  ([#767](https://github.com/Rawframe-Project/maul3d/pull/767))
- **Boxes that fell on each other's edges went deep into each other.** Two hulls that meet edge to
  edge are held at up to four points now, and not at one they can turn about. Of 400 columns of
  eight falling boxes, 13 are ever more than 10 cm in each other instead of 258.
  ([#761](https://github.com/Rawframe-Project/maul3d/pull/761))
- **A ray could fall through a floor of boxes where two of them meet**, in every release so far,
  once the floor was turned, and through the floor at the foot of a wall. Of 200,000 rays aimed at
  such lines 11,765 fell through a floor turned by quarters, 18,087 at any angle and 23,893 through
  a tilted one; now none does. It holds for `m3World_CastRayClosest`, `m3World_CastRayAll` and the
  rays of wheels and characters, between boxes and hulls. A real gap closes as well when it is no
  wider than the rounding: about 0.01 mm from 10 m away, and 1 mm from 1 km. Between a box and a
  mesh or a voxel chunk a ray can still fall through
  ([#773](https://github.com/Rawframe-Project/maul3d/issues/773)), and so can one straight down a
  wall of 17 boxes or more on each other
  ([#776](https://github.com/Rawframe-Project/maul3d/issues/776)).
  ([#771](https://github.com/Rawframe-Project/maul3d/pull/771))
- **A heap of thin bodies sank into itself when the world ran out of contact pairs.** A full table
  kept the pairs of the lowest shape numbers and dropped the rest, whether they touched or not. It
  keeps what touched in the last step now, then what is nearest. 2,000 plates with the default
  table lie 1.23 m high, as with room for all, and not 0.30. 2,000 cubes asleep on a mesh of
  50,000 vertices took 333 ms a step with a full table and take 1.7.
  ([#769](https://github.com/Rawframe-Project/maul3d/pull/769))
- **A character that a game moves itself could come out on top of a wall that closed on it, under
  a floor, or hundreds of meters up**, and could stand still for good where four tiles meet.
  `m3World_CollideMover` gives one way out for the whole capsule now, to the nearest clear place,
  and through no wall. `m3SolveMover` takes the move with the least overlaps where none is clear.
  Of 23,920 movers sunk or pressed at random 943 went wrong, and now none does. A mover that is
  deep in something costs more: 3 microseconds for 1 cm in a floor, and up to 160 where there is
  no way out. ([#765](https://github.com/Rawframe-Project/maul3d/pull/765),
  [#770](https://github.com/Rawframe-Project/maul3d/pull/770))

### Changed

- **Shape casts take 15 to 33 % fewer instructions**, and walking characters 3 to 15 % fewer, with
  the same answers. A heap of 10,000 falling boxes takes about 11 % fewer a step, since it has
  fewer deep contacts. ([#762](https://github.com/Rawframe-Project/maul3d/pull/762),
  [#761](https://github.com/Rawframe-Project/maul3d/pull/761))
- **Thin bodies that tumble cost more**, since their contacts follow the turn: 300 ragdolls down a
  flight of stairs take 2.4 % more instructions than in 1.17.2, and 2,000 capsules that fall about
  a fifth more. Cubes pay nothing.
  ([#767](https://github.com/Rawframe-Project/maul3d/pull/767))
- **A ray that passes many boxes by less than a hair costs more**: along the tops of a floor of
  boxes 2.1 to 2.4 microseconds instead of about half of one. Other rays take 4 to 10 % longer,
  the most at hulls with many corners.
  ([#771](https://github.com/Rawframe-Project/maul3d/pull/771))

### What to look at

- If you raised `pairCapacity` because `pairsDropped` grew, go by `touchingDropped` instead. In a
  dense heap of thin bodies some 18 pairs a body are near and 5 touch.
- If you move characters with `m3World_CollideMover` and `m3SolveMover`, a capsule that overlaps
  something by more than 1 mm gets other planes than before, and planes that contradict each other
  or hardly differ give another move. Meet a fast wall with a cast first: one whose middle has
  passed the capsule's still lets it out behind.

### Changed results

- Contacts of boxes and hulls with each other and with voxels, where edges meet; contacts of every
  body that is not as wide as it is high and turns by more than about 3 degrees in a step; worlds
  whose pair table was full; and worlds in which the ray of a wheel or a character fell between
  two boxes.
- `M3_SOLVER_REV` rises to 56. Of the hashes that the tests pin, `STACK`, `VEHICLES`, `ROLLBACK`,
  `JOURNAL` and `ROLLBACK_SNAPSHOT` move, and of the bench `HULLJAM`, `MESHFIELD`, `MESHGRAND`,
  `JOINTRIG`, `RAGDOLLS`, `CITYBLOCK` and `SMOKE10K`. `MOVER` is new.

## [1.17.2](https://github.com/Rawframe-Project/maul3d/compare/v1.17.1...v1.17.2) (2026-12-31)

Joints and stacks hold still when a world takes fewer than 240 substeps a second: at 30 Hz with
4 substeps, as many servers run, or at 60 Hz with 2. If you step at 60 Hz with 4 substeps, the
default, or more often, no body moves differently, unless you made contacts much stiffer. That is
a step of `1.0f / 60.0f`: 0.0167, or the time a frame took, can be a little longer, and then
joints change a little.

**Update all players of a session together.** 1.17.2 refuses the snapshots of 1.17.1 with
`m3_errorVersion`, and a replay container of 1.17.1 at the snapshot it holds. A game that keeps
snapshots as saves meets that too: build the world anew from what the game itself knows, and
save again. The API stays.

**A bare journal tape of 1.17 is still taken, and can end otherwise without a sign** if it
stepped at fewer than 240 substeps a second, since a tape does not say which solver wrote it.
Record such tapes anew if you compare them by hash.

### Fixed

- **Bodies on joints were thrown about at fewer than 240 substeps a second**, for as long as the
  world ran: twelve links of a hanging chain at 5 to 13 m/s at 30 Hz with 4 substeps. Every kind
  of joint did it, from three links on. Now they hang still, since a joint takes at most a
  quarter of the substeps' rate as its hertz. A chain of thin links that swings hard under a
  heavy load can still tear at that rate
  ([#754](https://github.com/Rawframe-Project/maul3d/issues/754)).
  ([#750](https://github.com/Rawframe-Project/maul3d/issues/750),
  [#752](https://github.com/Rawframe-Project/maul3d/pull/752))
- **Low stacks shook for good there, and never slept.** Columns of four to seven boxes did, at
  110 to 230 mm/s. Now columns of up to 14 come to rest. For that a contact takes at most 3/16 of
  the substeps' rate, and **stacks sink a little more**: ten boxes of 1 m by 45 mm in all at 30 Hz
  with 4 substeps, where it was 26, and the highest column that stands for 30 seconds is 15 boxes
  instead of 16. At 60 Hz with a single substep five boxes sink by 42 mm.
  ([#752](https://github.com/Rawframe-Project/maul3d/pull/752))

### What to look at

- **If you made contacts stiffer with `m3World_SetContactTuning`**, a step holds them to 3/16 of
  its substeps' rate now: 45 Hz at 60 Hz with 4 substeps, 90 with 8. Take more substeps to go
  higher.
- If you took 8 substeps at 30 Hz to keep joints calm, 4 are enough again. For thin links under
  a heavy load that swing, stay at 8: they hold there.

### Changed results

- Joints change below 240 substeps a second and contacts at their default below 160, so at 50 Hz
  with 4 substeps the joints alone. Contacts tuned past 3/16 of the rate change at any rate.
- Of the hashes that the tests pin, `M3_ROLLBACK_SNAPSHOT_HASH` alone moves, since a snapshot
  carries the solver revision.
  ([#752](https://github.com/Rawframe-Project/maul3d/pull/752))

## [1.17.1](https://github.com/Rawframe-Project/maul3d/compare/v1.17.0...v1.17.1) (2026-12-31)

Rays that go far through many bodies are fast now, and shapes cast from tens of kilometers
away find the ground. No simulation moves: snapshots, tapes and containers of 1.17.0 are read
as before. The API stays.

### Changed

- **A ray goes through the world by its line, nearest first**, and no longer asks everything in
  the box around its whole way. The longer and the more slanted it is, and the more bodies lie
  in that box, the more it gains. In a pile of 10,000 boxes, 13 m wide, a slanted ray of 50 m
  takes 0.13 microseconds instead of 51, which is 380 times less, one of 10 m 10 times less
  and one of 2 m half. Among towers over 100 m a level or slanted ray of 50 m takes 16 to 22
  times less, and one of 2 m what it took. A ray that meets nothing at all takes 8 nanoseconds
  more. No answer changes. ([#740](https://github.com/Rawframe-Project/maul3d/pull/740))

### Fixed

- **A shape cast from 64 km or more fell through a ground plane.** Of the boxes 97 % did from
  64 km and all from 128 km, of the spheres and capsules 97 % from 512 km. Now none does, up to
  1,000 km. Rays always met it. ([#743](https://github.com/Rawframe-Project/maul3d/issues/743),
  [#744](https://github.com/Rawframe-Project/maul3d/pull/744))
- **A box or a hull cast from 32 km or more could hit without a normal**, and from 128 km
  nearly always did. It gives the normal of the face it lands on.
  ([#741](https://github.com/Rawframe-Project/maul3d/issues/741),
  [#742](https://github.com/Rawframe-Project/maul3d/pull/742))

## [1.17.0](https://github.com/Rawframe-Project/maul3d/compare/v1.16.1...v1.17.0) (2026-12-31)

Fast bodies are held better, and what sleeps costs next to nothing. A bullet is no longer
passed by a fast body that crosses its way. A long body that spins no longer lands through
a thin wall. A fast ball rolls on the ground and not in it. A world with 20,000 sleeping
bodies and one awake takes about 20 microseconds a step instead of 440. The API stays.

Results change: **snapshots, journal tapes and replay containers of 1.16 are refused**
with `m3_errorVersion`, so record them anew. That holds for a bare tape too, which 1.16.1
still took from 1.16.0.

**Build your program again with these headers.** `m3CreateWorld` refuses a def made
with those of another minor version.

### Added

- **A bullet goes along with a fast body that meets it**, where it was run over or flown
  through before. It holds for a bullet that flies free, which touches nothing but that body
  and hangs on no joint, and for a body that is no lighter than the bullet. Of 200 shots at
  80 m/s at a target that carries a resting bullet away, all meet it now, and about 50 did.
  The guide says [what can still pass a bullet](https://github.com/Rawframe-Project/maul3d/blob/v1.17.0/docs/user/bodies-and-shapes.md).
  ([#727](https://github.com/Rawframe-Project/maul3d/pull/727))

### Changed

- **What sleeps or stands costs a step next to nothing.** 20,000 sleeping crates take 0.57
  million instructions a step instead of 10.3 million, and the same with one ball awake about
  20 microseconds instead of 440. What is awake costs what it did. No result moves by it.
  ([#732](https://github.com/Rawframe-Project/maul3d/pull/732))
- The default world takes 26.0 MiB instead of 29.8. The formula in the
  [guide](https://github.com/Rawframe-Project/maul3d/blob/v1.17.0/docs/user/limits.md) was out
  of date and is measured anew, so look again if you size `pairCapacity` by it.
  ([#732](https://github.com/Rawframe-Project/maul3d/pull/732))

### Fixed

- **A wall or a platform with `enableBullet` set stopped nothing that is fast.** The flag
  meant for bullets took it out of every sweep, so a ball at 100 m/s passed a wall of 4 cm in
  47 of 50 shots. A flag left on in a copied body def was enough. It counts on dynamic bodies
  only now. ([#731](https://github.com/Rawframe-Project/maul3d/pull/731))
- **A long body that spins and lands nearly flat went through a thin wall with one end**, in
  6 % of such landings of rods of 1 to 60 m, and sank an end into a plane in 15 %. Neither
  happens now, and the sweep takes fewer steps.
  ([#733](https://github.com/Rawframe-Project/maul3d/pull/733),
  [#737](https://github.com/Rawframe-Project/maul3d/pull/737))
- **Distances to long shapes were wrong**, by up to 15 mm at a box 100 m wide and 16 cm at one
  of a kilometer, and with them overlaps, shape casts, characters and the sweeps of fast
  bodies. They are right to 0.1 mm and 1.3 mm now.
  ([#737](https://github.com/Rawframe-Project/maul3d/pull/737))
- **A box or a cylinder cast onto a wide floor could give a wrong normal, or stop too early or
  too late**, by more than 12 mm in up to 9 % of the casts of a turned box onto a floor of a
  kilometer. In 4.8 million casts none does now.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546),
  [#737](https://github.com/Rawframe-Project/maul3d/pull/737))
- **A ball or a capsule that rolls fast lies on the ground.** It lay up to 185 mm deep in it
  at 100 m/s, and met the side of the next tile.
  ([#723](https://github.com/Rawframe-Project/maul3d/pull/723))
- **The joints of a disabled body rest, and so does a vehicle on a disabled chassis.** What
  hung on the body falls, and when it is enabled again the joint holds the two together as
  they are then. Cloth that is anchored to it goes on hanging.
  ([#729](https://github.com/Rawframe-Project/maul3d/pull/729))
- A joint between two bodies that are not dynamic drops the load it last bore, which could
  still break it. ([#729](https://github.com/Rawframe-Project/maul3d/pull/729))

### Changed results

- Every body that rolls: a marble run ends otherwise, by up to 1.7 mm at 5 rad/s for a ball
  of 50 cm. ([#723](https://github.com/Rawframe-Project/maul3d/pull/723))
- Whatever asks for a distance, mostly in the last bits and by more beside a shape wider than
  some 20 m: fast bodies, characters and movers, overlaps, shape casts and other queries,
  explosions, and the contacts of a capsule beside an edge of a hull and of a hull near a
  triangle that no axis finds. ([#733](https://github.com/Rawframe-Project/maul3d/pull/733),
  [#737](https://github.com/Rawframe-Project/maul3d/pull/737))
- Bullets: more blows in the air reach them, and more of those press them through what lies
  behind. Of 115,200 blows by dynamic bodies 105,319 land and 2.0 % of those go through the
  ground, where 67,514 landed and 0.4 % did; for kinematic bodies it is 8.6 % instead of 5.8.
  Nearly all are thin plates that can move
  ([#736](https://github.com/Rawframe-Project/maul3d/issues/736)). On a plane 68 of 13,323 are
  below it for up to 3 seconds.
  ([#727](https://github.com/Rawframe-Project/maul3d/pull/727))
- Long bodies on rough ground: a step brings one more than 2 mm deeper than it was 0.84 % more
  often, by a search over ninety random starts (125.91 times before, 126.97 now; three standard
  errors). Two seconds later as many lie deep as before, 1,349 and 1,352 of 46,080
  ([#739](https://github.com/Rawframe-Project/maul3d/issues/739)).
  ([#733](https://github.com/Rawframe-Project/maul3d/pull/733))
- Slim capsules that roll at 200 rad/s and more hop, one of 10 cm radius at 20 m/s by about
  5 cm, where they lay in the ground before
  ([#722](https://github.com/Rawframe-Project/maul3d/issues/722)).
  ([#723](https://github.com/Rawframe-Project/maul3d/pull/723))

## [1.16.1](https://github.com/Rawframe-Project/maul3d/compare/v1.16.0...v1.16.1) (2026-12-29)

A patch for games with rollback. A restored world now keeps the same pairs of sleeping
bodies as the one that ran on, and a world no longer writes a snapshot that it refuses
itself. The API stays, and a step costs what it did, with many joints up to 0.1 % more.

**Update all players of a session together.** 1.16.1 refuses the snapshots of 1.16.0 with
`m3_errorVersion`, and a replay container of 1.16.0 at the snapshot it holds. A game that
keeps snapshots as saves meets that too: build the world anew from what the game itself
knows, as for a new minor version, and save again.

**A bare journal tape of 1.16.0 is still taken, and can end otherwise without a sign**, since
a tape does not say which solver wrote it. Record tapes that you compare by hash anew.

### Fixed

- **A body that was moved with `m3Body_SetTransform` and put to sleep again before the next
  step kept the contacts of the place it had left**, so a restored world parted from the one
  that ran on. That happened in any world, also with room for all pairs. Three rarer ways to
  the same fault are gone too: a static sphere or capsule that gets another size beside a
  sleeping body, a step of half a second or more in which a body wakes and falls asleep
  again, and a sleeping pair that found no room in `pairCapacity`.
  ([#717](https://github.com/Rawframe-Project/maul3d/pull/717))
- **A world could write a snapshot that `m3World_Restore` refuses** with `m3_errorFormat`,
  when a body came past `M3_SPEED_LIMIT`: a disabled one that a joint or
  `leanStabilization` went on pushing, or any body as fast as it may be, by rounding.
  ([#718](https://github.com/Rawframe-Project/maul3d/pull/718))
- **A fast body with a locked axis could leave a slope with many times its speed**, since the
  sweep that lifts it off a face turned the speed on the locked axis into the free ones.
  ([#718](https://github.com/Rawframe-Project/maul3d/pull/718))
- `m3Counters.pairsDropped` counts a pair that finds no room once in every step, in a
  restored world as in the one that ran on. It counted some of them twice.
  ([#717](https://github.com/Rawframe-Project/maul3d/pull/717))

### Changed results

- A body as fast as its cap can be one step of a float slower than before. That moves two of
  the hashes that the tests pin, `M3_WARM_CONTACTS_HASH` and `M3_WARM_JOINTS_HASH`.
  `M3_ROLLBACK_SNAPSHOT_HASH` moves as well, since a snapshot carries the solver revision.
  ([#718](https://github.com/Rawframe-Project/maul3d/pull/718))
- A static sphere or capsule that gets another size wakes a body whose shapes lie far from
  its origin, and a parked car with a wheel over it, even where no pair changes.
  ([#717](https://github.com/Rawframe-Project/maul3d/pull/717))
- A world without room for its pairs searches around each sleeping body in every step until
  `pairCapacity` is raised. `m3Counters.pairsDropped` tells whether yours is one.
  ([#717](https://github.com/Rawframe-Project/maul3d/pull/717))

## [1.16.0](https://github.com/Rawframe-Project/maul3d/compare/v1.15.1...v1.16.0) (2026-12-27)

Soft bodies cost much less. Jellies take about a third of the time they took in 1.15,
cloth and capes a quarter to a half less. Soft bodies under a high `pressure` come to
rest. And making a voxel chunk no longer writes past a small stack.

Results change: **snapshots, journal tapes and replay containers of 1.15 are refused**
with `m3_errorVersion`, so record them anew.

**Build your program again with these headers.** `m3CreateWorld` refuses a def made
with those of another minor version.

**Check the stack of your threads.** Give the thread that calls the library at least
128 KiB, and those that run its tasks at least 64. A step takes up to 61 KiB on x86-64,
about as before. A task takes up to 56, where the guide promised 48 for an optimized
build. Emscripten gives a program 64 KiB unless `-sSTACK_SIZE` says otherwise, which is
too little.
([threads and stacks](https://github.com/Rawframe-Project/maul3d/blob/v1.16.0/docs/user/determinism.md))

A step in microseconds, 1.15.1 and 1.16.0, 4 substeps, on a Ryzen 9 9950X and on a Mac
with an M5 Pro:

| | x86, 1 thread | x86, 8 threads | Mac, 1 thread | Mac, 8 threads |
|---|---|---|---|---|
| four jellies on crates | 352, 130 | 410, 162 | 338, 101 | 368, 110 |
| a cloth on 16 anchors | 187, 124 | 207, 146 | 182, 95 | 200, 104 |
| four ragdolls with capes | 389, 292 | 461, 336 | 352, 224 | 382, 242 |
| 300 crates and a hanging cloth | 302, 242 | 311, 257 | 290, 207 | 283, 193 |
| 3,000 crates and a hanging cloth | 2,371, 2,189 | 1,086, 1,036 | 1,900, 1,824 | 805, 712 |

More threads still do not help the soft bodies themselves. Against Jolt's soft bodies, one
thread on x86 and the same number of substeps, jellies take 1.4 times as long, with less
stretch and at rest. **Cloth and capes are still behind:** 1.8 times for a cloth that
hangs, 3 to 5 for cloth and capes that a body holds. They are next.
([#687](https://github.com/Rawframe-Project/maul3d/issues/687#issuecomment-8129146318))

### Changed results

- **Soft bodies end in other places.** Jellies hold their lengths better than before.
  Sheets, ropes and capes stretch as they did.
  ([#700](https://github.com/Rawframe-Project/maul3d/pull/700),
  [#707](https://github.com/Rawframe-Project/maul3d/pull/707))
- **Long solids that a body or a pin holds at one end stretch more at 4 substeps:** the
  edges of a beam of 40 x 3 x 3 by 1.7 % on average, where it was 1.2, and those of a plate
  of 16 x 2 x 16 by 1.5, where it was 0.7. At 8 substeps they do not.
  ([#707](https://github.com/Rawframe-Project/maul3d/pull/707),
  [how far solids stretch](https://github.com/Rawframe-Project/maul3d/blob/v1.16.0/docs/user/soft-bodies.md))
- **The worst edge of a thin body of tetrahedra that hangs from its corners is further
  off** at every number of substeps: 14.0, 4.0 and 1.2 % at 2, 4 and 8, where it was 9.1,
  2.5 and 0.6, while the average stays.
  ([#707](https://github.com/Rawframe-Project/maul3d/pull/707))
- **Stiff blocks under `pressure` end at another size.** At a pressure of 2 and a
  `compliance` of 0 they are some 3 % larger. At 2.5 and more they stop at 2.4 times their
  volume, and with a `compliance` of 1e-4 a pressure of 5 gives 2.6 times at 2 substeps and
  3.4 at 4. A larger `compliance` brings them closer to what you ask for, and so do more
  substeps, unless it is 0.
  ([#703](https://github.com/Rawframe-Project/maul3d/pull/703),
  [#707](https://github.com/Rawframe-Project/maul3d/pull/707))

### Changed

- **Making a soft body takes longer,** once: 0.04 ms for a jelly of 8 x 8 x 8, where it
  took 0.003, and 0.007 ms for a sheet of 22 x 22, where it took 0.002.
  ([#700](https://github.com/Rawframe-Project/maul3d/pull/700),
  [#707](https://github.com/Rawframe-Project/maul3d/pull/707))
- **Ropes take about 5 % longer** in a step.
  ([#707](https://github.com/Rawframe-Project/maul3d/pull/707))
- **A world with room for soft bodies takes 0.12 MiB more.**
  ([#707](https://github.com/Rawframe-Project/maul3d/pull/707))

### Fixed

- **Making or carving a voxel chunk no longer needs 73 KiB of stack.** It could
  write over other data, without a word, where a thread has 64 KiB, as a program built with
  Emscripten has by default. It takes 30 KiB now, and 42 in a build without optimization.
  ([#709](https://github.com/Rawframe-Project/maul3d/pull/709),
  [#708](https://github.com/Rawframe-Project/maul3d/issues/708))
- **A stiff soft body under a high `pressure` comes to rest.** A block under a
  pressure of 3 tore about at 29 m/s, alone in an empty world, and turned faster and
  faster. A turn you give it stays.
  ([#703](https://github.com/Rawframe-Project/maul3d/pull/703),
  [#698](https://github.com/Rawframe-Project/maul3d/issues/698))
- **A soft body that is pushed into a third one meets it in the same substep** if the
  third one was made after the one that pushes, and one substep later if before.
  ([#704](https://github.com/Rawframe-Project/maul3d/pull/704),
  [#696](https://github.com/Rawframe-Project/maul3d/issues/696))
- **A forged snapshot or tape can no longer bring in what no world holds:** impulses that
  a joint of its type does not have, values past a contact's points, and a negative zero in
  a field that is not used.
  ([#709](https://github.com/Rawframe-Project/maul3d/pull/709),
  [#702](https://github.com/Rawframe-Project/maul3d/issues/702),
  [#701](https://github.com/Rawframe-Project/maul3d/pull/701))

## [1.15.1](https://github.com/Rawframe-Project/maul3d/compare/v1.15.0...v1.15.1) (2026-12-27)

No code changes and no result moves: snapshots, journal tapes and replay containers of
1.15.0 stay valid. This release puts right what the library says about where it comes from.

**If you pass the library on, as source or inside a program, add two license texts to
ours.** 44 source files follow code of Box3D or Box2D by Erin Catto, both under the MIT
license, which asks that its text and the copyright line go with every copy. No release
from 0.1.0 to 1.15.0 said so or had the texts. Take
[`LICENSES/`](https://github.com/Rawframe-Project/maul3d/tree/v1.15.1/LICENSES) from
here: the two texts fit all of those releases too, so you need not update for them.

### Fixed

- **The code that follows Box3D and Box2D is credited.** Each of the 44 files says whose
  it is, what is theirs and what is ours, and the README no longer says that the library
  uses no outside code.
  ([#692](https://github.com/Rawframe-Project/maul3d/pull/692),
  [#691](https://github.com/Rawframe-Project/maul3d/issues/691),
  [which files](https://github.com/Rawframe-Project/maul3d/blob/v1.15.1/docs/internals/overview.md#where-the-code-comes-from))
- **`cmake --install` installs the licenses**, `LICENSE` and both texts, to
  `share/licenses/maul3d/`. No earlier one did.
  ([#692](https://github.com/Rawframe-Project/maul3d/pull/692),
  [#694](https://github.com/Rawframe-Project/maul3d/pull/694))

## [1.15.0](https://github.com/Rawframe-Project/maul3d/compare/v1.14.3...v1.15.0) (2026-12-27)

What falls lands whole. A crate that falls flat on a plane, a box or another convex
shape used to be found with one corner in the ground and pushed out at an angle; now it
stays within a millimeter of where it fell. Dropped stacks stand more often, and a heap
comes to rest sooner: 10,000 falling boxes take 15 to 20 % less time on x86 and on a
Mac. On meshes, height fields and voxels little changes yet: a tilted crate can
still be thrown over there ([#673](https://github.com/Rawframe-Project/maul3d/issues/673)).

Cloth and jelly lie still, and they weigh what they weigh. They could crumple, boil on
the floor or spin by themselves, and they threw light things about. What is left of it: a
block under a `pressure` of 1.5 that hangs from a light ball does not come to rest
([#688](https://github.com/Rawframe-Project/maul3d/issues/688)). A crate under a jelly stays where it is, however light, and what
holds a body feels a soft body on it: a motor slips, a spring gives way, a joint breaks.
Soft bodies take more time for it: 1.3 to 2.2 times that of 1.14.3 in scenes made of
them, about 0.1 ms a step for a ragdoll with a cape of 96 particles on one thread of a
Ryzen 9 9950X, and more threads do not help them
([#687](https://github.com/Rawframe-Project/maul3d/issues/687)). Every world's scratch
grows, by 1.3 MiB at the default capacities.

Results change: **snapshots, journal tapes and replay containers of 1.14 are refused**
with `m3_errorVersion`, so record them anew.

**Build your program again with these headers.** `m3CreateWorld` refuses a def made
with those of another minor version.

A step's time as a multiple of Jolt's in the same run, 1.14.3 and 1.15.0:

| | x86, 1 thread | x86, 8 threads | Mac, 1 thread | Mac, 8 threads |
|---|---|---|---|---|
| a pyramid of 1,240 boxes | 0.70, 0.70 | 0.58, 0.58 | 0.95, 0.96 | 0.73, 0.72 |
| 160 ragdolls in a heap | 1.14, 1.19 | 0.89, 0.91 | 1.23, 1.27 | 1.08, 1.10 |
| 10,000 boxes falling asleep | 1.48, 1.20 | 1.83, 1.51 | 1.60, 1.27 | 2.15, 1.83 |
| 100 cars | 0.47, 0.47 | 0.35, 0.36 | 0.35, 0.36 | 0.34, 0.34 |

### Changed results

- **Two hulls, or a hull and a plane, that meet within the step get their whole contact
  in it.** Of 3,456 dropped towers of four boxes 2,736 stand, where 2,085 did. A cube
  that falls flat slides 0.1 mm where it slid 6.9 mm, and one of 5 cm that falls at 20 m/s no
  longer tips over. A touch can be told one step earlier than before.
  ([#668](https://github.com/Rawframe-Project/maul3d/pull/668),
  [how bodies land](https://github.com/Rawframe-Project/maul3d/blob/v1.15.0/docs/internals/performance.md#what-stands-and-what-slides))
- **A crate asleep on a lift wakes in the step the lift starts, with every shape.**
  ([#668](https://github.com/Rawframe-Project/maul3d/pull/668))
- **The speed of a kinematic body is known one step earlier** to all that touch it, the
  wheels of a car on a moving platform too.
  ([#668](https://github.com/Rawframe-Project/maul3d/pull/668))
- **A hanging sheet stretches otherwise:** the most stretched edge of one of 16 x 16 that
  hangs from two corners is 11.4 % longer at 4 substeps, where it was 10.9 %, but all of
  them 0.25 % on average, where it was 0.43 %. More substeps make it stiffer.
  ([#671](https://github.com/Rawframe-Project/maul3d/pull/671),
  [soft bodies](https://github.com/Rawframe-Project/maul3d/blob/v1.15.0/docs/user/soft-bodies.md))
- **A particle that is anchored to a body no longer collides with shapes:** it goes where
  its body goes, also through a wall when it stands out from the body. What another soft
  body does to it, the body feels. Two joined particles no longer collide with each other.
  ([#680](https://github.com/Rawframe-Project/maul3d/pull/680))

### Fixed

- **Cloth and jelly no longer crumple or fly apart by themselves.** A jelly that lay on
  the floor had particles at 40 m/s and lies still now.
  ([#671](https://github.com/Rawframe-Project/maul3d/pull/671),
  [#665](https://github.com/Rawframe-Project/maul3d/issues/665))
- **A soft body under `pressure` no longer starts to spin**, and `maxDeviation` holds
  under pressure, which could take a particle past it by up to 40 %.
  ([#672](https://github.com/Rawframe-Project/maul3d/pull/672),
  [#666](https://github.com/Rawframe-Project/maul3d/issues/666))
- **Soft bodies no longer throw light things about.** A crate of 0.2 kg came off a jelly
  at 90 m/s and now at 5, and one that lies on the ground stays there.
  ([#680](https://github.com/Rawframe-Project/maul3d/pull/680),
  [#667](https://github.com/Rawframe-Project/maul3d/issues/667))
- **Motors, springs and break limits feel a soft body's weight.** A platform of 0.2 kg on
  a weld that breaks at 40 N held a jelly of 56 N, and reported 2.
  ([#680](https://github.com/Rawframe-Project/maul3d/pull/680))
- **A car with a locked or limited differential no longer pulls away with a wheel in the
  air, brakes when it lands, or starts by itself where another car was removed.**
  ([#678](https://github.com/Rawframe-Project/maul3d/pull/678),
  [#677](https://github.com/Rawframe-Project/maul3d/issues/677),
  [#674](https://github.com/Rawframe-Project/maul3d/pull/674))
- **A forged snapshot can no longer push a body that is created after it**, by a force
  left in an unused slot.
  ([#674](https://github.com/Rawframe-Project/maul3d/pull/674))

## [1.14.3](https://github.com/Rawframe-Project/maul3d/compare/v1.14.2...v1.14.3) (2026-12-26)

A world in which most bodies sleep steps in about half the time. 10,000 boxes that fall
into heaps and settle are still behind
[Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md):
1.53 times its time on one thread of an M5 Pro and 2.08 times on eight, where 1.14.2 took
1.58 and 2.13 in the same runs.

**No result changes.** Snapshots, journal tapes and replay containers of 1.14.2 open and
go on as they did, and nothing has to be built again but the library.

10,000 boxes that have come to rest on a floor, on one thread, microseconds a step:

| | Ryzen 9 9950X, 1.14.2 | 1.14.3 | M5 Pro, 1.14.2 | 1.14.3 |
|---|---|---|---|---|
| all asleep | 689 | 251 | 494 | 244 |
| 20 more boxes in flight beside them | 712 | 284 | 524 | 274 |
| 40 more boxes whose pairs change | 704 | 325 | 538 | 303 |

The Ryzen was not quiet when this was timed.

### Faster

- **What sleeps is left where it lies.** Each step copied the contacts of every pair from
  one place to another, asleep or not, and read them again for the events, the islands
  and the solver. When a step finds the same pairs as the last one, they stay in their
  place, and what sleeps far from all that is awake is not looked at. A step in which the
  pairs change still copies all of them.
  ([#662](https://github.com/Rawframe-Project/maul3d/pull/662),
  [#466](https://github.com/Rawframe-Project/maul3d/issues/466))

### Cost

- Where everything is awake, a step takes up to 0.7 % more instructions.

## [1.14.2](https://github.com/Rawframe-Project/maul3d/compare/v1.14.1...v1.14.2) (2026-12-26)

Ragdolls take about a third fewer instructions on one thread. On eight workers that spin
between tasks, 160 of them are now ahead of
[Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md)
on x86. On one thread, on a Mac and on a pool whose threads sleep they are still behind,
and so are 10,000 boxes everywhere.

**No result changes.** Snapshots, journal tapes and replay containers of 1.14.1 open and
go on as they did, and nothing has to be built again but the library.

On a Mac with an M5 Pro, a step's time as a multiple of Jolt's in the same run, the
middle of three rounds:

| Scene | 1 thread, 1.14.1 | 1.14.2 | 8 threads, 1.14.1 | 1.14.2 |
|---|---|---|---|---|
| pyramid of 1,240 boxes | 1.00 | 0.97 | 0.72 | 0.70 |
| 10,000 boxes that fall asleep | 1.74 | 1.63 | 2.24 | 2.20 |
| 160 ragdolls | 1.69 | 1.24 | 1.23 | 1.09 |
| 100 vehicles | 0.35 | 0.35 | 0.34 | 0.34 |

On x86 the PC was too busy to time the finished release. Two of its changes were timed
alone while it was calm: with the joints' change the ragdolls went from 1.66 to 1.26 on
one thread, from 0.89 to 0.77 on eight workers that spin, and from 1.76 to 1.56 on
Jolt's own pool; with the change to the pairs the boxes went from 1.72 to 1.63 on one
thread. What a step of the whole release asks of one thread does not hang on the load:
31 % fewer instructions for the ragdolls, 5.5 % for the pyramid, 4 % for the boxes.

### Faster

- **Ball joints and hinges are solved eight at a time.** That holds for a ball with a
  twist limit or a cone, or neither, and for a hinge with limits or without, where eight
  of a kind share no moving body. Joints with a spring, a motor or a drive, and the
  other kinds, are solved one by one as before.
  ([#658](https://github.com/Rawframe-Project/maul3d/pull/658),
  [#465](https://github.com/Rawframe-Project/maul3d/issues/465))
- **A step no longer searches for each pair of shapes in the last step's list.**
  ([#659](https://github.com/Rawframe-Project/maul3d/pull/659),
  [#466](https://github.com/Rawframe-Project/maul3d/issues/466))
- **A body's inertia is worked out once a step** and not for each of its contacts and
  joints. ([#661](https://github.com/Rawframe-Project/maul3d/pull/661))

### Cost

- Where many bodies move and few of them touch, a step takes about 1 % more
  instructions.
- A world takes 36 bytes more of the step's scratch for each body of `bodyCapacity` and
  16 for each joint of `jointCapacity`: 37 KiB for the default world.
  ([limits](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/limits.md))

### Known

- The entries under Known of 1.14.1 still hold.

## [1.14.1](https://github.com/Rawframe-Project/maul3d/compare/v1.14.0...v1.14.1) (2026-12-26)

A step is faster on one thread, and on several if your workers spin for a moment
between tasks, on x86 and on a Mac. On eight such threads of a PC 160 ragdolls now take
about as long as in
[Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md);
on one thread, and on a Mac, they are still behind, as are 10,000 boxes everywhere. The
release also fixes a body that turned faster and faster by itself.

**Snapshots of 1.14.0 are refused** with `m3_errorVersion`, and so is the snapshot
inside a replay container of 1.14.0, which itself still opens: record them anew.
Programs built with 1.14.0's headers keep working. Results change only where a touching
body loses its rolling resistance.

A step's time as a multiple of Jolt's in the same run, 1.14.0 and 1.14.1:

| Scene | Threads | x86, 1.14.0 | 1.14.1 | Mac, 1.14.0 | 1.14.1 |
|---|---|---|---|---|---|
| pyramid of 1,240 boxes | 1 | 0.87 | 0.79 | 1.12 | 1.00 |
| | 8 | 0.68 | 0.62 | 0.98 | 0.74 |
| 10,000 boxes that fall asleep | 1 | 1.97 | 1.73 | 1.92 | 1.72 |
| | 8 | 2.78 | 1.77 | 3.10 | 2.26 |
| 160 ragdolls | 1 | 2.23 | 1.69 | 2.16 | 1.68 |
| | 8 | 1.12 | 1.01 | 1.52 | 1.22 |
| 100 vehicles | 1 | 0.69 | 0.45 | 0.53 | 0.35 |
| | 8 | 0.50 | 0.35 | 0.50 | 0.34 |

The middle of three rounds; on x86 that is so for the pyramid, the boxes and the ragdolls
on eight threads, and the others are the mean of two, taken while other programs kept
about four of the PC's 32 CPUs busy. The performance page has that busier run.

### Fixed

- **A body no longer turns by itself once its floor has lost its rolling resistance.**
  A ball that lay still spun at 11 rad/s four seconds after
  `m3Shape_SetRollingResistance` set it to 0, and at 40 if the friction went to 0 with
  it. A ball that rolled from painted cells with resistance onto cells without did the
  same.
  ([#652](https://github.com/Rawframe-Project/maul3d/pull/652),
  [#651](https://github.com/Rawframe-Project/maul3d/issues/651))

### Faster

- **More of a step runs on your workers:** the search for pairs, the preparation of
  the contacts, where the bodies begin, which moved fast, and their bounds.
  ([#643](https://github.com/Rawframe-Project/maul3d/pull/643),
  [#646](https://github.com/Rawframe-Project/maul3d/pull/646),
  [#466](https://github.com/Rawframe-Project/maul3d/issues/466))
- **Free bodies turn eight at a time,** which takes most from vehicles and ragdolls.
  ([#647](https://github.com/Rawframe-Project/maul3d/pull/647))
- **Joints share their setup between the passes that find the bodies at the same
  place.** ([#649](https://github.com/Rawframe-Project/maul3d/pull/649),
  [#465](https://github.com/Rawframe-Project/maul3d/issues/465))
- **The tree of the shapes is built by splitting and not by sorting.**
  ([#648](https://github.com/Rawframe-Project/maul3d/pull/648))

### For hosts with their own workers

- **A step hands over up to twelve tasks, where it was five.** It waits for each before
  it hands over the next, so one is pending at any time, as before, and a small limit
  on pending tasks is enough.
- **A pool that wakes a thread for each task gains less.** On Jolt's own pool at eight
  threads of the PC the 10,000 boxes went from 3.9 to 3.3 ms, and the ragdolls and the
  pyramid take about as long as before: 3.0 and 2.6 ms, where Jolt takes 1.7 and 2.5.
  Workers that spin take 2.0, 1.6 and 1.5 ms for the three.

### Known

- **A journal tape of 1.14.0 replays without a refusal.** It ends on other bits if a
  touching body loses its rolling resistance in it; every other tape replays as it was.
  A tape does not say which solver recorded it
  ([#654](https://github.com/Rawframe-Project/maul3d/issues/654)).
- The entries under Known of 1.14.0 still hold.

### Cost

- A joint of `jointCapacity` takes 1,845 bytes of the step's scratch instead of 593:
  78 KiB more for the default 64 joints.
  ([limits](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/limits.md))

## [1.14.0](https://github.com/Rawframe-Project/maul3d/compare/v1.13.1...v1.14.0) (2026-12-26)

A column of boxes now stands by itself. Ten boxes of 10 cm fell over within a
second and twenty of 1 m within four, awake and untouched; both stand now, at the
default settings. The same change makes a pyramid of 1,240 boxes as fast as in
[Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md)
or faster on eight threads, and on one thread on x86; on one thread of a Mac it takes
1.12 times Jolt's time. Results change: **snapshots, journal tapes and replay
containers of 1.13 are refused** with `m3_errorVersion`, so record them anew.

**Build your program again with these headers.** `m3CreateWorld` refuses a def made
with those of another minor version.

A step's time as a multiple of Jolt's in the same run, 1.13.1 and 1.14.0:

| Scene | Threads | x86, 1.13.1 | 1.14.0 | Mac, 1.13.1 | 1.14.0 |
|---|---|---|---|---|---|
| pyramid of 1,240 boxes | 1 | 1.18 | 0.87 | 1.47 | 1.12 |
| | 8 | 0.77 | 0.70 | 1.04 | 0.95 |
| 10,000 boxes that fall asleep | 1 | 2.40 | 2.01 | 2.35 | 1.91 |
| | 8 | 2.96 | 2.76 | 3.44 | 3.15 |
| 160 ragdolls | 1 | 2.21 | 2.19 | 2.14 | 2.15 |
| | 8 | 1.18 | 1.16 | 1.53 | 1.50 |
| 100 vehicles | 1 | 0.67 | 0.70 | 0.53 | 0.53 |
| | 8 | 0.52 | 0.50 | 0.49 | 0.53 |

The middle of four runs on x86 and of three on the Mac. Still behind Jolt: the
10,000 boxes and the ragdolls, on both machines.

### Changed results

- **Two hulls that hardly move, and a hull on a plane, keep their contact from step to
  step.** Before, it was made anew each step and leaned over with the boxes. Friction
  and slopes are as they were: a 2 cm box on a tilting platform slips at 32.7 degrees
  in both releases. The idea is Box3D's contact recycling; the code is ours.
  ([#638](https://github.com/Rawframe-Project/maul3d/pull/638),
  [#466](https://github.com/Rawframe-Project/maul3d/issues/466),
  [stacks](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/bodies-and-shapes.md#stacks))
- **A rotation or a direction that is near unit length is taken at unit length** by
  every call. `m3Body_SetTransform`, a shape's `localRotation`, a servo's or a
  spherical joint's target, the wind and the box queries kept it as it came, up to a
  percent off: a floor turned by (0, 0.707, 0, 0.707) held a crate 50 m out by a
  contact three centimetres beside it.
  ([#638](https://github.com/Rawframe-Project/maul3d/pull/638))
- **A voxel edit and a water volume wake only the bodies they reach.** They also woke
  some that slept up to 10 cm beside.
  ([#641](https://github.com/Rawframe-Project/maul3d/pull/641),
  [#628](https://github.com/Rawframe-Project/maul3d/issues/628))
- **A character no longer misses a floor hundreds of metres wide made of one box.**
  Of 30,000 casts at a floor of 200 m, 48 missed it before and none does now.
  ([#641](https://github.com/Rawframe-Project/maul3d/pull/641))

### New

- **Every shape a sweep meets, in order:** `m3World_CastSphereAll`,
  `m3World_CastCapsuleAll`, `m3World_CastBoxAll` and `m3World_CastHullAll`, by the
  rules of `m3World_CastRayAll`. For all that a sword's swing passes, or the sensors
  before the wall.
  ([#642](https://github.com/Rawframe-Project/maul3d/pull/642),
  [#639](https://github.com/Rawframe-Project/maul3d/issues/639),
  [queries](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/queries-and-events.md))

### Cost

- A world takes 120 bytes more for each pair of its `pairCapacity`: 59.2 MB instead
  of 55.2 for 4,096 bodies and shapes.
- A snapshot of 1,000 crates takes 0.92 MB instead of 0.82, and about a tenth longer
  to restore.
- A step of a sleeping world takes 2.6 to 4.2 % more instructions.
- 100 vehicles on one thread take 0.70 of Jolt's time on x86, 0.67 before; on the Mac
  the same instructions as before.

### Known

- Tall or small columns still fall at the default settings: 40 boxes of 1 m, 20 of
  10 cm, ten dice of 1 cm. Stiffer contacts with more substeps hold them; the page on
  [stacks](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/bodies-and-shapes.md#stacks)
  has the two lines.
- The entries under Known of 1.13.0 still hold, but for the two of #628.

## [1.13.1](https://github.com/Rawframe-Project/maul3d/compare/v1.13.0...v1.13.1) (2026-12-25)

In this release a step is faster, most of all on several threads. On eight threads
of a Mac a pyramid of boxes went from 1.47 to 1.08 times Jolt's time, and 160
ragdolls from 3.17 to 1.52. Still behind: 10,000 boxes that fall asleep, at 3.54
times, and on one thread the pyramid at 1.51 and the ragdolls at 2.13; ragdolls on
one thread take as long as before. No result changes: a world steps to the same bits
as in 1.13.0.

Snapshots, journal tapes and replay containers of 1.13.0 open, and programs built
with its headers keep working.

A step in ms on a Mac, and how many times
[Jolt's](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md)
that is:

| Scene | Threads | 1.13.0 | 1.13.1 | times Jolt's, 1.13.0 | 1.13.1 |
|---|---|---|---|---|---|
| 160 ragdolls | 1 | 5.0 | 5.0 | 2.15 | 2.13 |
| | 2 | 4.5 | 3.2 | 2.62 | 1.89 |
| | 4 | 4.0 | 2.1 | 3.52 | 1.84 |
| | 8 | 4.3 | 2.1 | 3.17 | 1.52 |
| pyramid of 1,240 boxes | 1 | 8.6 | 6.4 | 2.00 | 1.51 |
| | 2 | 5.6 | 4.1 | 1.77 | 1.31 |
| | 4 | 3.8 | 2.7 | 1.76 | 1.25 |
| | 8 | 3.5 | 2.6 | 1.47 | 1.08 |
| 10,000 boxes that fall asleep | 1 | 8.4 | 6.9 | 2.90 | 2.34 |
| | 2 | 5.9 | 4.6 | 3.26 | 2.54 |
| | 4 | 4.4 | 3.3 | 4.26 | 3.17 |
| | 8 | 4.3 | 3.1 | 4.97 | 3.54 |
| 100 vehicles | 1 | 0.16 | 0.16 | 0.54 | 0.54 |
| | 8 | 0.18 | 0.16 | 0.57 | 0.52 |

### Known

- The entries under Known of 1.13.0 still hold.

### Faster

- **Joints, bodies and the preparation of contacts are solved on your workers
  too.** Before, only the contacts were. A step hands over up to five tasks now, one
  after the other. ([#633](https://github.com/Rawframe-Project/maul3d/pull/633),
  [#465](https://github.com/Rawframe-Project/maul3d/issues/465))
- **The test of two hulls that touch is about twice as fast.** Two boxes take 48 to
  63 % of the instructions they took, and drums of 48 corners 27 to 46 %.
  ([#634](https://github.com/Rawframe-Project/maul3d/pull/634),
  [#464](https://github.com/Rawframe-Project/maul3d/issues/464),
  [#466](https://github.com/Rawframe-Project/maul3d/issues/466))
- **A small world no longer pays for your task hooks.** Work too small to be worth
  waking a worker stays on the calling thread: a world of 10 crates takes 12 µs a
  step with or without hooks, where it took 34 with a pool whose threads sleep.
  ([#633](https://github.com/Rawframe-Project/maul3d/pull/633))
- **A long rope no longer pays for workers it cannot use.** One made link by link
  has to be solved in order and stays on the calling thread: 1,000 links take 976 µs
  a step on eight threads in place of 1,016. **Make every other joint first and then
  the rest, and it takes 589**; the order is part of the results, so it has to be the
  same on every machine.
  ([#636](https://github.com/Rawframe-Project/maul3d/pull/636),
  [joints](https://github.com/Rawframe-Project/maul3d/blob/main/docs/user/joints.md#ropes-and-worker-threads))

### Cost

Beside [Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md),
instructions of a step on one thread, x86:

| Scene | 1.13.0 | 1.13.1 | times Jolt's |
|---|---|---|---|
| pyramid of 1,240 boxes | 164.9 M | 114.8 M | 2.11 |
| 160 ragdolls | 79.3 M | 78.1 M | 3.03 |
| 10,000 boxes that fall asleep | 150.8 M | 113.8 M | 3.83 |
| 100 vehicles | 2.51 M | 2.49 M | 0.83 |
| a ray | 2,963 | 2,963 | 1.29 |
| a sphere cast | 9,987 | 10,018 | 1.45 |

In the benchmark's own scenes a step takes from 13 % fewer instructions to 0.1 %
more, on one thread. A world takes up to 5 bytes a joint and 1 byte a body more for
a step's own work.

## [1.13.0](https://github.com/Rawframe-Project/maul3d/compare/v1.12.1...v1.13.0) (2026-12-25)

In this release a world pays for what is in it. The arrays of a wood of 100,000
capsules take 70 MB in place of 650, a step beside it 184 µs in place of 1,156,
and a snapshot is as long as what is in the world: 3 KB for one crate in a world
made for 4,096 bodies, where it was 9 MB.

**Which snapshots open.** One of 1.12.1 still opens, and goes on to the same
bits. One of 1.12.0 or before is refused with `m3_errorVersion`, and so are the
journal tapes and replay containers of every 1.12. 1.12 opens none of 1.13.

**Build your program again with these headers.** `m3CreateWorld` refuses a def
made with those of another minor version.

**No result of a step changes.** A shape cast can answer otherwise than in
1.12.1 (see Fixed), so a game whose rules rest on casts runs one version on all
its machines.

**What to change in your code:**

- **Keep and send `*bytesOut` bytes of a snapshot.** `m3World_GetSnapshotSize` is
  now the most one takes and no longer its length. A program that keeps the
  larger number goes on working, since the rest is zeros and a restore passes
  over it, but it stores far more than it needs. One that compares the two for
  equality has to stop.
- **A snapshot into a capacity of 0 gives a length now**, the exact one, though it
  still returns `m3_errorCapacity`. It gave 0 before, as every other failure still
  does. A program that looks at the length alone has to look at the result.
- **A create of a box can be refused for memory.** The world takes the memory of
  a hull with the first shape that needs it, so a box can now get
  `m3_errorCapacity` from your allocator, as `shape.h` always said it may.
  `m3WorldDef.hullReserve` takes it when the world is created.

### Known

- A character's own cast in the step can still miss a floor hundreds of metres
  wide made of one box, as the public casts could until now. It changes with the
  next release that changes results.
  ([#628](https://github.com/Rawframe-Project/maul3d/issues/628))
- A voxel edit, and a water volume that is made or destroyed, can wake a body
  that sleeps up to 10 cm beside it.
  ([#628](https://github.com/Rawframe-Project/maul3d/issues/628))
- A cast at a floor of one box 1 km wide can be off by centimetres, and at 4 km
  by most of a metre. Cut ground that wide into pieces, or use a height field or
  a plane.
- A cast shape more than about 600 km across can hit what it only passes.
- The entries under Known of 1.12.1 still hold.

### Added

- **A snapshot holds what is in use of the world**, not every place it was made
  for. In a world made for 4,096 bodies, on a Mac:

  | In the world | Length | Write | Restore |
  |---|---|---|---|
  | 1 crate | 9.0 MB to 3 KB | 170 to 12 µs | 636 to 146 µs |
  | 1,000 crates in layers | 9.0 to 0.8 MB | 171 to 18 µs | 813 to 319 µs |
  | 4,000 crates in layers | 9.0 to 3.5 MB | 170 to 51 µs | 1,330 to 1,081 µs |

  It clears the rest of the buffer it is given, and any buffer that it fits in
  will do. A capacity of 0 asks for the exact length.
  ([#629](https://github.com/Rawframe-Project/maul3d/pull/629),
  [#630](https://github.com/Rawframe-Project/maul3d/pull/630),
  [#625](https://github.com/Rawframe-Project/maul3d/issues/625))
- **A cast's hit says which triangle or cell it struck**: `m3CastHit.element`, the
  triangle by its place among the indices the mesh was made from, or the cell of
  a height field; -1 on other shapes. A game can look up data of its own there,
  past the eight painted materials.
  ([#630](https://github.com/Rawframe-Project/maul3d/pull/630))
- `m3WorldDef.hullReserve`: how many different hulls take their memory when the
  world is created.
  ([#624](https://github.com/Rawframe-Project/maul3d/pull/624))

### Faster and smaller

- **A step does not look at shapes that stand.** 200 balls that roll beside
  upright capsules on static bodies of 64, a step on one thread of a Mac:

  | Capsules | 1.12.1 | 1.13.0 |
  |---|---|---|
  | 1,000 | 130 µs | 122 µs |
  | 10,000 | 223 µs | 129 µs |
  | 100,000 | 1,156 µs | 184 µs |

  With a body for each, 100,000 take 1,835 µs in place of 3,008.
  ([#626](https://github.com/Rawframe-Project/maul3d/pull/626),
  [#621](https://github.com/Rawframe-Project/maul3d/issues/621))
- **Only a shape with a hull takes the memory of one.** The arrays of a world with
  room for 100,000 shapes and 16,384 pairs take 70 MB in place of 650, those of
  a default world 11.8 MB in place of 23.3, and those of one for 10,000 bodies
  58 MB in place of 114. Each different hull adds 5.8 KB when it is first used.
  ([#624](https://github.com/Rawframe-Project/maul3d/pull/624),
  [#621](https://github.com/Rawframe-Project/maul3d/issues/621))
- **The search for pairs runs on your workers** and remembers what it found.
  160 ragdolls take 5.2 ms a step on one thread of a Mac in place of 6.5, and 4.3
  in place of 5.8 on eight. It takes 24 bytes a pair of `pairCapacity`: 0.4 MB in
  a default world, 1.9 MB in one made for 10,000 bodies.
  ([#622](https://github.com/Rawframe-Project/maul3d/pull/622))

### Fixed

- **A cast of a box, a cylinder, a hull or a capsule no longer goes through a
  wide floor.** Of 60,000 casts straight down at a box floor 200 m wide
  these missed in 1.12.1: 968 turned boxes, 1,030 cylinders, 1,152 hulls and 373
  capsules. Now none does. The same goes for `m3World_CastMover`.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **A snapshot from outside cannot hide a shape.** One whose tree of boxes was
  damaged on purpose could let bodies fall through a shape; a restore now mends or
  refuses it.
  ([#626](https://github.com/Rawframe-Project/maul3d/pull/626))

### Cost

Beside [Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md),
instructions of a step on one thread, x86:

| Scene | 1.12.1 | 1.13.0 | times Jolt's |
|---|---|---|---|
| pyramid of 1,240 boxes | 164.7 M | 164.9 M | 3.03 |
| 160 ragdolls | 88.5 M | 79.3 M | 3.07 |
| 10,000 boxes that fall asleep | 150.9 M | 150.8 M | 5.07 |
| 100 vehicles | 2.50 M | 2.51 M | 0.83 |
| a ray | 2,963 | 2,963 | 1.29 |
| a sphere cast | 9,971 | 9,987 | 1.44 |

In the benchmark's own scenes it is from 2.7 % less to 0.2 % more.

## [1.12.1](https://github.com/Rawframe-Project/maul3d/compare/v1.12.0...v1.12.1) (2026-12-25)

In this release crates slide over level floors made of several pieces.

**Snapshots of 1.12.0 are refused** with `m3_errorVersion`, since a step can
come out otherwise. A replay container of 1.12.0 still opens, but the snapshot
in it is refused. Journal tapes of 1.12.0 replay and can lead to another state.
Programs built with the headers of 1.12.0 keep working.

**Results change** where a box or a hull slides over an edge that is level with
the floor it stands on. Everything else steps as in 1.12.0.

### Known

- **A thin plate can get over a ledge it used to stop at.** A box goes over a
  ledge of up to 5 mm that is no higher than half the box: one of 8 mm over a
  ledge of 3 mm. A wedge that is thin at its front does so over up to 5 mm of a
  mesh from 8 mm of height on.
- **Voxel chunks side by side that differ in height by 3 mm still stop crates,**
  143 of 256 in the measurement below. Chunks that are level do not.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- The other entries under Known of 1.12.0 still hold, but the one on crates that
  slide over a level floor.

### Fixed

- **A crate slides over a level floor made of several pieces, or over the inner
  edges of a mesh, as over one box.** It could stop dead or hop there. Crates
  that slide without friction over 12 m of level floor, 0.5 to 20 m/s, 256 runs
  on each floor; stopped, and lost more than 5 % of their speed:

  | The floor | 1.12.0 | 1.12.1 |
  |---|---|---|
  | Boxes of 1 m side by side | 103 and 119 | 0 and 0 |
  | Meshes of 1 m side by side | 33 and 47 | 0 and 0 |
  | One mesh with squares of 1 m | 4 and 55 | 0 and 0 |
  | Boxes of 1 m, every other one 3 mm higher | 144 and 146 | 0 and 5 |
  | Boxes of 1 m, every other one 10 mm higher | 164 and 167 | 164 and 167 |

  It holds for every hull, and for ground that moves, as a lift, a raft or
  planks. Walls and banks stop what they stopped.
  ([#619](https://github.com/Rawframe-Project/maul3d/pull/619),
  [#562](https://github.com/Rawframe-Project/maul3d/issues/562))

### Cost

Beside [Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md),
instructions of a step on one thread, x86: 10,000 boxes that fall asleep take
2.7 % more than in 1.12.0, a pyramid of 1,240 boxes 1.5 % more and 160 ragdolls
0.7 % more. In the benchmark's own scenes it is up to 1.5 % more.

## [1.12.0](https://github.com/Rawframe-Project/maul3d/compare/v1.11.0...v1.12.0) (2026-12-25)

This release has one new call: a force that acts in every step and still lets a
resting body fall asleep.

**Build your program again with these headers.** `m3CreateWorld` refuses a
def made with those of another minor version. Snapshots, journal tapes and
replay containers of 1.11.0 are refused as well, not read, all with
`m3_errorVersion`. A journal's format is version 14 now, for the new call's
record.

**No result changes.** A world that does not make the new call steps to the
same bits as in 1.11.0.

### Known

- The entries under Known of 1.11.0 still hold.
- **A crate that slides over a level floor can stop dead or hop,** where its
  front meets the edge between two pieces of the floor. This is no new fault:
  1.11.0 steps to the same bits. Crates that slide without friction over 12 m
  of level floor, 0.5 to 20 m/s, 256 runs on each floor:

  | The floor | Stopped | Lost more than 5 % of their speed |
  |---|---|---|
  | Boxes of 1 m side by side | 103 | 119 |
  | Meshes of 1 m side by side | 33 | 47 |
  | One mesh with squares of 1 m | 4 | 55 |
  | Height fields or voxel chunks side by side | 0 | 0 |

  Where crates slide, use a height field, voxel chunks or one large box until
  this is mended. Balls and capsules keep their speed on all five floors but in
  1 of 2,560 runs, and hop by more than 5 mm in 19.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))

### Added

- **`m3Body_ApplyForceKeepAsleep`** adds a force for the next step as
  `m3Body_ApplyForce` does, but wakes nothing and keeps nothing awake. It is
  for a wind, a conveyor or a magnet that acts in every step: with
  `m3Body_ApplyForce` a crate that friction holds against it never sleeps.
  - An awake body moves to the same bits under both calls. It falls asleep once
    it has been slow for half a second, also where the force would move it very
    slowly.
  - A sleeping body takes nothing, now or when it wakes. That is no misuse and
    is not journaled. Wake it with `m3Body_SetAwake` when the force becomes
    strong enough to move it.

  ([#617](https://github.com/Rawframe-Project/maul3d/pull/617),
  [#615](https://github.com/Rawframe-Project/maul3d/issues/615))

### Cost

Beside [Jolt](https://github.com/Rawframe-Project/maul3d/blob/main/docs/internals/performance.md),
measured anew on x86. The figure is Maul3D's over Jolt's, so above 1 is slower:

| | Instructions, 1.8.0 | Instructions, 1.12.0 | Time | Time on 8 threads |
|---|---|---|---|---|
| Boxes that fall asleep, 10,000 | 4.46 | 4.95 | 2.87 | 4.44 |
| Ragdolls, 160 | 3.27 | 3.41 | 2.67 | 3.53 |
| A pyramid of 1,240 boxes | 2.78 | 2.98 | 1.58 | 1.19 |
| Sphere casts | 1.34 | 1.44 | 1.26 | |
| Rays | 1.25 | 1.29 | 1.29 | |
| Vehicles, 100 | 0.91 | 0.83 | 0.70 | 0.50 |

This release costs what 1.11.0 does.

## [1.11.0](https://github.com/Rawframe-Project/maul3d/compare/v1.10.0...v1.11.0) (2026-12-24)

In this release a body in a groove, or on a small step of the ground, is held
from every side and comes to rest, and one call lists every contact of a world.

**Build your program again with these headers.** `m3CreateWorld` refuses a
def made with those of another minor version. Snapshots, journal tapes and
replay containers of 1.10.0 are refused as well, not read, all with
`m3_errorVersion`. A snapshot's format is version 13 now.

**Results change in two places:**

- where a body touches a mesh, a height field or a voxel chunk in several
  directions at once, or is about to;
- where a pre-solve callback turns a contact down and accepts it again while
  the two shapes still touch. It builds its push up from nothing then, where
  it started from an old one.

Everything else steps as in 1.10.0.

**If you add up `normalImpulses`:** `m3Body_GetContactData` and
`m3Shape_GetContactData` still give one entry for a pair of shapes. Where the
pair touches in several directions it is the one that pushed most, and a sum
leaves the others out. The new `m3Body_GetContactManifolds` and
`m3Shape_GetContactManifolds` list them all.

### Known

- **A crate on a small step of the ground can still turn for good,** though
  less often than in 1.10.0 and more slowly. A crate of 8 cm let go over plates
  of 5 to 20 mm, at 30, 60 and 120 steps a second and with one and four times
  the weight, 5,184 falls on each ground. Those that still turn faster than
  0.5 rad/s:

  | | 1.10.0 | 1.11.0 |
  |---|---|---|
  | Mesh | 4,156 | 3,143 |
  | Height field | 4,135 | 3,082 |
  | Voxel chunk | 373 | 79 |

  On steps of 5 mm it is hardly rarer at all, and with samples of 1 cm it is
  as frequent as before.
  ([#594](https://github.com/Rawframe-Project/maul3d/issues/594),
  [#605](https://github.com/Rawframe-Project/maul3d/issues/605))
- **Seldom, a slow body goes up to 3 mm deeper into rough ground in a step**
  than it did in 1.10.0. Far more often it goes less deep (below).
- Balls and capsules roll to and fro in a half pipe for more than 10 seconds,
  as in 1.10.0: nothing brakes a rolling body unless you set a rolling
  resistance.
- The other entries under Known of 1.9.0 and 1.9.1 still hold, but those on
  bodies that rest on two sides of one shape and on what sleeps on a shape
  that is destroyed.

### Added

- **`m3World_GetContactData`** lists every touching contact of a world in one
  pass, those of sleeping bodies too and sensors left out. If you ask for the
  contacts of many bodies, call it once a step instead of
  `m3Body_GetContactData` for each: that one goes through all contacts of the
  world every time.
  ([#611](https://github.com/Rawframe-Project/maul3d/pull/611))
- **`m3Body_GetContactManifolds` and `m3Shape_GetContactManifolds`** list a
  contact for each direction a pair of shapes touches in.
  ([#606](https://github.com/Rawframe-Project/maul3d/pull/606))
- **`m3WorldDef.furtherCapacity`** is the room for all directions of a pair
  after its first, 196 bytes each. Left at 0 it is a quarter of the pairs. The
  world takes the room with its first mesh, height field or voxel chunk: 1.9 MB
  beside 55 MB for 4,800 bodies. `m3Counters.furtherCount` says how much a
  step used. Where it runs out, the later pairs are held in one direction, as
  in 1.10.0, and `m3Counters.furtherDropped` counts what was left out.
  ([#606](https://github.com/Rawframe-Project/maul3d/pull/606))

### Changed

- **A body is held in up to four directions by one mesh, height field or voxel
  chunk.** It was held in one at a time, so in a groove it rocked from side to
  side. You no longer have to make each side a shape of its own. Awake after
  10 seconds, on meshes and height fields together:

  | | 1.10.0 | 1.11.0 |
  |---|---|---|
  | Balls, capsules and boxes in a V groove, 288 | 285 | 0 |
  | Boxes in a half pipe, 48 | 42 | 0 |

  Of 1,000 crates in heaps on bumpy ground, awake after 6 seconds:

  | | 1.10.0 | 1.11.0 |
  |---|---|---|
  | Mesh | 967 | 139 |
  | Height field | 914 | 173 |

  Slow bodies on rough ground also sink into it less often. Steps that took one
  more than 2 mm deeper:

  | | 1.10.0 | 1.11.0 |
  |---|---|---|
  | Balls and capsules, 38,400 | 4,153 | 405 |
  | Boards, rods, capsules and compounds, 23,040 | 1,046 | 516 |

  ([#606](https://github.com/Rawframe-Project/maul3d/pull/606),
  [#539](https://github.com/Rawframe-Project/maul3d/issues/539),
  [#608](https://github.com/Rawframe-Project/maul3d/issues/608))

### Fixed

- **A contact your pre-solve callback turns down tells impulses of 0.** It kept
  those of the last step that solved it, so a crate that fell through a one-way
  platform still counted as held.
  ([#614](https://github.com/Rawframe-Project/maul3d/pull/614),
  [#613](https://github.com/Rawframe-Project/maul3d/issues/613))

### Cost

**Mixed shapes that still fall onto a height field take 26 % more instructions
a step.** A large mesh and a voxel fort take 6 % more, and heaps that sleep on
flat ground 4 to 7 %, about 0.1 million for 1,000 crates. Stacks, joints,
vehicles, ragdolls, a city and characters take up to 2 % more. The heaps on
bumpy ground above take 55 to 58 % fewer, as most of them sleep.

## [1.10.0](https://github.com/Rawframe-Project/maul3d/compare/v1.9.1...v1.10.0) (2026-12-24)

In this release what lies on ground that is destroyed wakes, and a game that
streams its ground can say that it should not.

**Destroying a shape or a body wakes what sleeps on it.** Up to 1.9.1 it stayed
asleep in the air. If your game streams its ground out and wants to find what
lies on it where it was, call `m3DestroyBodyKeepAsleep` or
`m3DestroyShapeKeepAsleep` instead: they wake nothing. What sleeps there falls
once something wakes it, and wakes to lie as before when the ground is created
again.

**Build your program again with these headers.** `m3CreateWorld` refuses a
def made with those of another minor version. Snapshots, journal tapes and
replay containers of 1.9.x are refused as well, all with `m3_errorVersion`.

**Results change only after a shape or a body is destroyed, and where a parked
vehicle wakes** (below). Everything else steps as in 1.9.1.

### Known

- The entries under Known of 1.9.0 and 1.9.1 still hold, but the one on what
  sleeps on a shape or a body that is destroyed.

### Added

- **`m3DestroyBodyKeepAsleep` and `m3DestroyShapeKeepAsleep`** destroy without
  waking what sleeps on the body or the shape, or is joined to the body. The
  C# binding has the first.
  ([#601](https://github.com/Rawframe-Project/maul3d/pull/601))

### Changed

- **What sleeps on a destroyed shape or body wakes.** So does a parked vehicle,
  and now also when static ground is moved, disabled, refiltered or created
  under its wheels: it stands on the rays of its wheels, and these calls did
  not see it.
  ([#601](https://github.com/Rawframe-Project/maul3d/pull/601),
  [#600](https://github.com/Rawframe-Project/maul3d/issues/600))

## [1.9.1](https://github.com/Rawframe-Project/maul3d/compare/v1.9.0...v1.9.1) (2026-12-24)

In this release a host with small thread stacks can no longer crash in a
height field contact, and bodies on voxels come to rest.

**Who can crash with 1.9.0:** a program on glibc, that is, on most Linux
systems, that gives the library tasks, runs them on threads with exactly the
64 KiB of stack the docs ask for, and has a height field in its world. glibc
keeps a thread's own thread-local data in its stack, and a height field
contact took up to 57 KiB where the docs promised 48. With the library built
by GCC 14 for AVX2, 3 KiB of the host's own data were enough to crash; with
2 KiB it ran. Built for less than AVX2 or by Clang there was more room.

**Until you update,** give the threads that run the tasks 128 KiB of stack or
more. A program without tasks, or whose threads have the system's usual
stack, is not touched by this. The library asks for 64 KiB as before, and a
test now measures it.

**Snapshots of 1.9.0 are refused, and no replay of it goes on bit for bit.**
`m3World_Restore` answers `m3_errorVersion`, since this release continues
worlds with voxels differently. That holds for the snapshot in a replay
container too: `m3DecodeReplay` reads the container, and restoring its
snapshot is refused. A journal tape of 1.9.0 is read, but its steps are made
again with the new rules, so it can end on another state, without an error.
The formats stay as they were.

**Results change where a body touches several boxes of a voxel chunk at
once,** and after an edit that cuts a part of a chunk loose. Everything else
steps as in 1.9.0.

### Known

- **What sleeps on a shape or a body that is destroyed stays asleep in the
  air,** in every release so far, and so does a parked vehicle whose ground
  is moved or disabled. Wake them yourself, with `m3Body_SetAwake`.
  ([#600](https://github.com/Rawframe-Project/maul3d/issues/600))
- **A body on a step of a mesh under 2 cm high can rock and never come to
  rest,** in every release so far: a crate of 8 cm on a plate of 4 by 4 cm,
  5 to 15 mm high, turned at 2.6 to 4.4 rad/s for good. It is held by points on
  the floor below too, which it does not touch. A plate that is a shape of
  its own is right.
  ([#594](https://github.com/Rawframe-Project/maul3d/issues/594))
- **A body that rests on two sides of one shape often never falls asleep,**
  as in 1.9.0. On rough voxels it is much rarer now: of 300 slabs 86 are
  awake after 5 seconds, where it was 290.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))
- The other entries under Known of 1.9.0 still hold.

### Fixed

- **A height field contact keeps under 48 KiB of stack.** It takes 45 at the
  most now. In a build without optimization the bound is 56 KiB, which the
  docs did not say.
  ([#598](https://github.com/Rawframe-Project/maul3d/pull/598),
  [#597](https://github.com/Rawframe-Project/maul3d/issues/597))
- **A body that lies on several boxes of a voxel chunk is held by all of
  them.** It was held by one at a time, rocked, sank in and stayed awake.
  Bodies still awake after they were dropped or put down:

  | | 1.9.0 | 1.9.1 |
  |---|---|---|
  | Put down on whole floors over cavities, 19,200 | 154 | 0 |
  | Dropped in craters, 3,840 | 844 | 620 |
  | Dropped among stumps, 3,840 | 1,556 | 666 |

  ([#592](https://github.com/Rawframe-Project/maul3d/pull/592),
  [#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A voxel pillar cut at its foot wakes what sleeps on its top.** The part
  that came loose was gone, and the body stayed in the air. It is so for
  `m3VoxelChunkShape_ClearVoxel`, `m3VoxelChunkShape_ClearBox` and the
  carve of `m3World_Explode`.
  ([#596](https://github.com/Rawframe-Project/maul3d/pull/596),
  [#595](https://github.com/Rawframe-Project/maul3d/issues/595))

### Cost

On level ground a step costs what it did, within 1 %. On rough voxels, while
all bodies move, balls and capsules cost 3 to 4 % more, crates 2 % less, and
slabs from 8 % less to 2 % more.

## [1.9.0](https://github.com/Rawframe-Project/maul3d/compare/v1.8.9...v1.9.0) (2026-12-23)

In this release a game can float its bodies on water it makes itself, and
long beams lie right on the edges of a mesh.

**Build your program again with these headers.** `m3CreateWorld` refuses a
def made with those of another minor version. Snapshots, journal tapes and
replay containers of 1.8.x are refused as well, all with `m3_errorVersion`.

**Results change for boxes and hulls on meshes and height fields,** where
one of their long edges is nearly parallel to an edge of a triangle.
Everything else steps as in 1.8.9, and so do all scenes whose results the
library pins.

### Known

- **A body that rests on two sides of one shape often never falls asleep,**
  as in earlier releases. It is held by one side after the other and
  rocks, because a pair of shapes has one contact with one direction. Of
  300 bodies each, on ground made to be hard, awake after 5 seconds:

  | | One shape | A shape for each face or column |
  |---|---|---|
  | Beams dropped among the ridges of a mesh | 257 | 21 |
  | Balls, capsules and boxes in a V groove of a mesh | 289 | 0 |
  | Slabs on rough voxels | 290 | 2 |

  Where it matters, make each side a shape of its own. It is worked on for
  a later release.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539),
  [#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A capsule deeper in a mesh than its radius can be pushed out a little
  too far or not far enough** where it is nearly parallel to an edge: by up
  to 1 cm for one of 2 m. That is read from the code, not measured.
  ([#589](https://github.com/Rawframe-Project/maul3d/issues/589))
- The other entries under Known of 1.8.9 still hold, but the one on long
  edges, which is mended.

### Added

- **`m3Shape_GetSubmergedPart` tells how much of a shape lies below a
  plane:** the volume, its center, the volume of the whole and the area the
  surface cuts out, for a sphere, a capsule, a box or another hull. The
  game keeps the waves, the currents and as many waters as it likes, and
  pushes its bodies with the answer. `m3WaterVolume` stays as it is, for
  still pools.
  ([#591](https://github.com/Rawframe-Project/maul3d/pull/591),
  [#578](https://github.com/Rawframe-Project/maul3d/issues/578))

  A long boat asks in slices, each with the wave over its middle. Here
  `WaveAt` is the game's own, and the boat's length runs along its x axis:

  ```c
  m3Slab slab = {0};
  slab.origin = m3Body_GetPosition(world, boat);
  slab.axis = m3Body_GetWorldVector(world, boat, (m3Vec3){1, 0, 0});
  for (int i = 0; i < 4; ++i)
  {
      slab.low = length * (0.25f * (float)i - 0.5f);
      slab.high = length * (0.25f * (float)(i + 1) - 0.5f);
      m3Vec3 up;
      m3Pos3 surface = WaveAt(&slab, time, &up);
      m3SubmergedPart part;
      if (m3Shape_GetSubmergedPart(world, hull, surface, up, &slab,
                                   &part) == m3_success)
      {
          m3Vec3 g = m3World_GetGravity(world);
          m3Vec3 lift = m3MulSV3(-1000.0f * part.volume, g);
          m3Body_ApplyForceAtPoint(world, boat, lift, part.center);
      }
  }
  ```

  Slices that share a plane share nothing else and leave nothing out. The
  center is always a point to use, also of a shape that is dry; only the
  volume can be 0. Every force wakes a body, so one that is pushed before
  each step never falls asleep.
  [Water](https://github.com/Rawframe-Project/maul3d/blob/v1.9.0/docs/user/water.md)
  has the whole of it, with drag, currents and how long a slice may be. The
  C# binding has the call too.

### Fixed

- **A long edge that crosses the edge of a triangle at a tiny angle lies
  where it should.** Of 171,000 contacts of beams with a mesh's edge at
  under 0.3 degrees 1,274 were more than 5 mm off, the worst 5 cm, and
  1,159 touched where the two were apart. Now 78 are more than 5 mm off,
  none more than 1 cm, and none touches where the two are apart.
  ([#588](https://github.com/Rawframe-Project/maul3d/pull/588),
  [#576](https://github.com/Rawframe-Project/maul3d/issues/576))

### Cost

A step costs what it did in 1.8.9. Crates and planks on a height field cost
1 to 2 % less. The new question takes about 6,000 instructions for a box
that the surface cuts, under half a microsecond, and 1,100 for one wholly
above or below it. A slice costs two to three times one plane.

## [1.8.9](https://github.com/Rawframe-Project/maul3d/compare/v1.8.8...v1.8.9) (2026-12-23)

In this release balls and capsules go over a floor of many tiles as over one
piece, and an edge no longer touches what passes it.

**Snapshots of 1.8.8 are refused, and no replay of it goes on bit for bit.**
`m3World_Restore` answers `m3_errorVersion`, since this release continues
most worlds differently. That holds for the snapshot in a replay container
too: `m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.8 is read, but its steps are made again with
the new rules, so it can end on another state, without an error. The
formats stay as they were.

**Results change in almost every world in which something moves:** where a
capsule touches an edge or a corner, where a ball or a capsule goes over or
rests at a level seam between two shapes, and where a body comes at an edge
or a corner of another and the direction between them turns before they
touch. A body that slides or rolls on one flat shape goes on as before. Of
the scenes whose results the library pins, those of stacks, piles, ragdolls,
jointed bodies and a block of voxel towers end elsewhere than in 1.8.8, and
those of vehicles, voxel walls that break and soft bodies end where they did.

### Known

- **A body buried in voxels leaves by the nearest open face, which can be
  the wrong one for a game.** In the lower half of a solid ground that is
  the underside, and beside a small cavity it is the cavity, where the body
  stays. Look first whether a place is free before you put a body there.
- **A long edge that crosses the edge of a triangle at under 0.3 degrees
  can lie some centimeters too deep or too high** on a mesh or a height
  field, in every release so far: 7 of 1,000 such contacts of beams were
  over 5 mm off, the worst 5 cm. A box that lies flat on a triangle is
  right.
  ([#576](https://github.com/Rawframe-Project/maul3d/issues/576))
- **Bodies in craters and among stumps of voxels often do not fall
  asleep:** of 7,680 bodies 27 % were awake after 3 seconds. A chunk gives
  a body one contact, from the box of cells it touches deepest.
  ([#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A body wedged in a shaft can be pushed out through a bottom one cell
  thick.** It is rare: of 7,680 bodies dropped on craters and stumps none
  was, but nothing in this release mends it.
- **A step of some millimeters between tiles still throws a ball or a
  capsule up now and then:** about 1 in 10,000 of those that crossed steps
  of up to 6 mm did worse than over the same step without a seam. In 1.8.8
  it was 1 in 20. Of those that land on such lines 1 in 300 does, mostly
  capsules that land lying and hop: 1 in 8,000 higher than 10 cm, the worst
  98 cm. In 1.8.8 it was 1 in 6, and 1 in 43 higher than 10 cm.
  ([#587](https://github.com/Rawframe-Project/maul3d/issues/587))
- **A body that leaves the end of a face in the very step in which it lands
  is held at the face's height for that step,** as in 1.8.8. With
  restitution it can bounce just past a table's end.
- **A lift more than 5 mm off the floor beside it is a step.** Balls and
  capsules that meet its edge hop or stop, as at any ledge.
  ([#561](https://github.com/Rawframe-Project/maul3d/issues/561))
- **A body that turns as it hits a solid can swing deep into it within one
  step.** One end touches, and the other comes around before the next
  contacts are found. Of 6,264 bodies that flew at posts, rails, wall ends
  and plates at up to 200 m/s, 42 went on into the solid, and 76 of 6,244
  in 1.8.8: capsules, crates and planks, no ball.
  ([#558](https://github.com/Rawframe-Project/maul3d/issues/558))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100 thin
  coins, plates and casings does, seconds after it was thrown. Balls and
  cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A ball that rolls fast lies deep in the ground:** one of 10 cm radius
  37 mm at 20 m/s and 75 at 30. More substeps help. Where it lies deeper
  than half its radius it still loses way on a mesh or a height field: 10
  cm at 30 m/s, 20 cm at 50.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **A fast body that grazes a solid can go on over it,** since 1.8.5, when
  it hits it by less than a quarter of its thickness, measured from its
  middle to its nearest face, and no contact finds it: a ball of 50 cm
  radius that would touch a post by less than 12 cm. At the edge of a
  single mesh sheet it is half.
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m. Sphere
  and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind.**
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape of
  its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **Balls and capsules no longer catch on the level seams of a floor.** Of
  6,000 that crossed level tiles at 0.5 to 10 m/s about 3,000 were slowed,
  thrown up or pushed aside, and now none is; of 1,680 small balls at 30 to
  50 m/s 795 were, and now none is. It holds for boxes, hulls, voxel
  chunks, meshes and height fields side by side, and for a lift, a sill or a
  raft beside them, as long as the ground is flat there and level within
  5 mm, and within less than half the radius of a very small body. Two
  slopes that meet keep their edges. A contact with such an edge stays in
  the lists with an impulse of zero, and a belt or a light plate beside a
  body does nothing to it until the body stands on it.
  ([#559](https://github.com/Rawframe-Project/maul3d/pull/559),
  [#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- **A capsule that touches an edge or a corner with its end gets the right
  contact.** Of 62,400 touches at a box, voxels and meshes 12,526 had none
  or a wrong one, and now all are right. An upright capsule no longer stops
  dead at a seam, one laid across a beam stays there, and a fast one hits a
  thin plate near its edge.
  ([#559](https://github.com/Rawframe-Project/maul3d/pull/559),
  [#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **An edge no longer hits what falls or runs past it.** That holds for a
  body that is beside the edge when a step begins. A contact kept the
  direction of the step's beginning; now it has the one the two will meet
  in, or none if they pass each other. Of 1,500 balls that fell past an
  edge 0.5 to 10 mm from it 879 were touched, and now none is, nor any
  capsule or crate. Such a contact stays in the lists with an impulse of
  zero. A clean low step throws a ball or a capsule no higher than it can.
  ([#585](https://github.com/Rawframe-Project/maul3d/pull/585),
  [#586](https://github.com/Rawframe-Project/maul3d/pull/586),
  [#583](https://github.com/Rawframe-Project/maul3d/issues/583))

### Cost

A step with 4,000 awake balls or capsules on box tiles of 1 m costs 6 to 23 %
less than in 1.8.8, as the edges beside a body are not solved any more. On
meshes it costs 2 to 3 % more than there, on whole voxel ground 2 %, and with
400 balls of 2 to 10 cells on voxels 5 %. These are counts on one thread. The
new work is done on the one that prepares the contacts, so with many workers
it is a larger share of a step.

## [1.8.8](https://github.com/Rawframe-Project/maul3d/compare/v1.8.7...v1.8.8) (2026-12-23)

In this release a voxel chunk that lets a body through by its filter is no
ground for it: a door for one team in a voxel wall begins where its opening
does.

**Snapshots of 1.8.7 are refused, as those of 1.8.6 were by 1.8.7.**
`m3World_Restore` answers `m3_errorVersion`, since this release may
continue one differently. That holds for the snapshot in a replay container
too: `m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.7 is read, but its steps are made again with
the new rules, so it can end on another state, without an error. The
formats stay as they were.

**Results change in one kind of world:** a body touches voxels, and one of
the chunks welded on there, beside or across a corner, does not collide
with that body. That is so by its mask or group, when its body is disabled,
or when a joint holds the two bodies and does not let them collide. All
other worlds go on as in 1.8.7. A game without such chunks gains nothing
here and can stay on 1.8.7, whose snapshots it then keeps.

### Known

- **A body buried in voxels leaves by the nearest open face, which can be
  the wrong one for a game.** In the lower half of a solid ground that is
  the underside, and beside a small cavity it is the cavity, where the body
  stays. Look first whether a place is free before you put a body there.
- **An edge hits bodies that pass it by some millimeters, and a low step
  throws them too high,** in 1.8.7 too. Of 1,500 balls that fell straight
  past an edge 0.5 to 10 mm from it, 879 were touched, and some lost half
  their speed. Capsules and crates are hit at a mesh or a height field,
  fewer capsules and no crates at boxes and voxels.
  ([#583](https://github.com/Rawframe-Project/maul3d/issues/583))
- **A long edge that crosses the edge of a triangle at under 0.3 degrees
  can lie some centimeters too deep or too high** on a mesh or a height
  field, in every release so far: 7 of 1,000 such contacts of beams were
  over 5 mm off, the worst 5 cm. A box that lies flat on a triangle is
  right.
  ([#576](https://github.com/Rawframe-Project/maul3d/issues/576))
- **Bodies in craters and among stumps of voxels often do not fall
  asleep:** of 7,680 about 3 in 10 were awake after 3 seconds. A chunk
  gives a body one contact, from the box of cells it touches deepest.
  ([#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A body wedged in a shaft can be pushed out through a bottom one cell
  thick,** as before: 3 of 7,680 bodies dropped on craters and stumps.
- **A capsule that touches an edge or a corner with its end gets a contact
  that points the wrong way, or none,** as in every release so far: about 3
  of 10 touches at a box or at voxels, and up to 1 of 10 at a mesh. At
  voxels it is 31.8 %. A player's upright capsule can stop dead at the seam
  of two tiles at 0.5 to 1 m/s, a fast one can fly through a thin plate
  near its edge, and one laid across a beam can fall off.
  ([#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **Balls and capsules catch on the seams of a floor of tiles.** Over 20 m
  of boxes 1 m wide, at 0.5 to 20 m/s, 192 of 540 capsules were stopped,
  and balls kept 76 % of their speed. Of 400 small balls at 30 to 50 m/s 60
  lost more than half their speed on boxes and 114 on meshes side by side.
  One mesh, one height field or one large box in place of many tiles has no
  such seams.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- **A body that turns as it hits a solid can swing deep into it within one
  step.** One end touches, and the other comes around before the next
  contacts are found. Of 6,244 bodies that flew at posts, rails, wall ends
  and plates at up to 200 m/s, 76 went on into the solid, this way or for
  want of a contact: capsules, crates and planks, no ball.
  ([#558](https://github.com/Rawframe-Project/maul3d/issues/558))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100 thin
  coins, plates and casings does, seconds after it was thrown. Balls and
  cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A ball that rolls fast lies deep in the ground:** one of 10 cm radius
  37 mm at 20 m/s and 75 at 30. More substeps help. Where it lies deeper
  than half its radius it still loses way on a mesh or a height field: 10
  cm at 30 m/s, 20 cm at 50.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **A fast body that grazes a solid can go on over it,** since 1.8.5, when
  it hits it by less than a quarter of its thickness, measured from its
  middle to its nearest face, and no contact finds it: a ball of 50 cm
  radius that would touch a post by less than 12 cm. At the edge of a
  single mesh sheet it is half.
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m. Sphere
  and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind.**
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape of
  its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **Voxel ground ends where the chunk beside it lets a body through.** The
  ground held bodies up over such a chunk as if it were solid. They stood
  in the air until their middle was about their own radius past the border,
  straight on and across a corner. Now a body goes as it does where that
  chunk is not there, to the bit: a ball rests on the edge, a crate on what
  is left of the floor, and a body buried beside the opening comes out into
  it. Two chunks in one place can still be a door for each team, whichever
  was made first. For a soft body, which takes no filter, only a disabled
  chunk is open.
  ([#580](https://github.com/Rawframe-Project/maul3d/pull/580),
  [#582](https://github.com/Rawframe-Project/maul3d/pull/582),
  [#577](https://github.com/Rawframe-Project/maul3d/issues/577))

### Cost

A step with 2,000 bodies on voxels costs 1 % more, one with 400 balls of 2
to 10 cells 3 %. A chunk takes four bytes more.

## [1.8.7](https://github.com/Rawframe-Project/maul3d/compare/v1.8.6...v1.8.7) (2026-12-23)

In this release a fast ball stays down where voxel chunks meet, and a box
that lies flat on a wide floor keeps its contact.

**Snapshots of 1.8.6 are refused, as those of 1.8.5 were by 1.8.6.**
`m3World_Restore` answers `m3_errorVersion`, since this release may
continue one differently. That holds for the snapshot in a replay container
too: `m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.6 is read, but its steps are made again with
the new rules, so it can end on another state, without an error. The
formats stay as they were.

**Results change for two kinds of worlds:**

- **A box or hull touches another box or hull.** Most contacts keep every
  bit. Another one comes out where two long edges are nearly parallel,
  which also happens between equal boxes: a pyramid of 55 settled 8.4 mm
  deep and not 9.5, one of 210 and towers of 5 and 10 went on as before.
- **A body touches a voxel chunk.** A box or hull does so anywhere on it,
  for the same reason as above. Any other body does where the ground is
  hollow below or of another depth in places, mostly near the border to
  another chunk, or where the body is longer than a chunk.

A world with neither goes on as in 1.8.6.

### Known

- **A body buried in voxels leaves by the nearest open face, which can be
  the wrong one for a game.** In the lower half of a solid ground that is
  the underside, and beside a small cavity it is the cavity, where the body
  stays. Look first whether a place is free before you put a body there.
- **Voxel ground holds bodies up over a chunk that lets them through by its
  filter,** in 1.8.6 too. Beside or across the corner of a chunk that does
  collide with them, they stand in the air until their middle is about
  their own radius past the border.
  ([#577](https://github.com/Rawframe-Project/maul3d/issues/577))
- **A long edge that crosses the edge of a triangle at under 0.3 degrees
  can lie some centimeters too deep or too high** on a mesh or a height
  field, in every release so far: 7 of 1,000 such contacts of beams were
  over 5 mm off, the worst 5 cm. A box that lies flat on a triangle is
  right.
  ([#576](https://github.com/Rawframe-Project/maul3d/issues/576))
- **Bodies in craters and among stumps of voxels often do not fall
  asleep,** as in 1.8.6: of 7,680 about 3 in 10 were awake after 3 seconds.
  A chunk gives a body one contact, from the box of cells it touches
  deepest.
  ([#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A body wedged in a shaft can be pushed out through a bottom one cell
  thick,** as before: 3 of 7,680 bodies dropped on craters and stumps.
- **A capsule that touches an edge or a corner with its end gets a contact
  that points the wrong way, or none,** as in every release so far: about 3
  of 10 touches at a box or at voxels, and up to 1 of 10 at a mesh. At
  voxels it is 31.8 %. A player's upright capsule can stop dead at the seam
  of two tiles at 0.5 to 1 m/s, a fast one can fly through a thin plate
  near its edge, and one laid across a beam can fall off.
  ([#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **Balls and capsules catch on the seams of a floor of tiles.** Over 20 m
  of boxes 1 m wide, at 0.5 to 20 m/s, 192 of 540 capsules were stopped,
  and balls kept 76 % of their speed. Of 400 small balls at 30 to 50 m/s 60
  lost more than half their speed on boxes and 114 on meshes side by side.
  One mesh, one height field or one large box in place of many tiles has no
  such seams.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- **A body that turns as it hits a solid can swing deep into it within one
  step.** One end touches, and the other comes around before the next
  contacts are found. Of 6,244 bodies that flew at posts, rails, wall ends
  and plates at up to 200 m/s, 76 went on into the solid, this way or for
  want of a contact: capsules, crates and planks, no ball. In 1.8.6 it is
  the same 76; its notes say 74, from an earlier run.
  ([#558](https://github.com/Rawframe-Project/maul3d/issues/558))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100 thin
  coins, plates and casings does, seconds after it was thrown. Balls and
  cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A ball that rolls fast lies deep in the ground:** one of 10 cm radius
  37 mm at 20 m/s and 75 at 30. More substeps help. Where it lies deeper
  than half its radius it still loses way on a mesh or a height field: 10
  cm at 30 m/s, 20 cm at 50.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **A fast body that grazes a solid can go on over it,** since 1.8.5, when
  it hits it by less than a quarter of its thickness, measured from its
  middle to its nearest face, and no contact finds it: a ball of 50 cm
  radius that would touch a post by less than 12 cm. At the edge of a
  single mesh sheet it is half.
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m. Sphere
  and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind.**
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape of
  its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **A ball stays down where voxel chunks meet over hollow ground.** The
  upper edge of a box of cells stood for an edge of the ground, though the
  floor went on level beside it. Of 10,800 balls with a radius of a fifth
  of a cell to ten cells that went over random floors at 1 to 32 m/s 768
  were slowed down or hopped, up to 5.8 m high. Now none is.
  ([#570](https://github.com/Rawframe-Project/maul3d/pull/570),
  [#569](https://github.com/Rawframe-Project/maul3d/issues/569))
- **A box or hull that lies flat on a wide one keeps its contact.** Two
  long edges that are nearly parallel gave a direction that was mostly
  rounding, and the two were taken for apart. The body then sank for some
  steps. Of 1,000 boxes flat on floors of 2 to 200 m it hit less than one,
  of hulls whose edges lie askew 9. Now it hits none in 340,000.
  ([#573](https://github.com/Rawframe-Project/maul3d/pull/573),
  [#571](https://github.com/Rawframe-Project/maul3d/issues/571))
- **Long edges that cross at a small angle have the right depth** also
  where a hull is not aligned with its own axes: 1.3 mm off at worst, where
  it was 32.
  ([#575](https://github.com/Rawframe-Project/maul3d/pull/575))

### Cost

A step with 2,000 bodies on voxels costs 1 % more on whole ground and 2 %
more over caves. Stacks of boxes cost the same. More goes to wide boxes on
small cells: a contact over an edge that is none is looked for once more.
Fifty boxes on cells of 10 cm, a little tilted and held so, in million
instructions a step, the mean and the worst step:

| | 1.8.6 | 1.8.7 |
|---|---|---|
| Crates of 2 m on the floor, tilt 0.01 | 18, 21 | 19, 23 |
| Crates of 10 m on the floor, tilt 0.002 | 150, 152 | 166, 187 |
| The same, tilt 0.01 | 87, 89 | 111, 113 |
| The same, tilt 0.01, a corner past the floor's end | 49, 58 | 86, 99 |
| The same, held 1 mm above the floor, tilt 0.002 | 142, 145 | 185, 189 |

## [1.8.6](https://github.com/Rawframe-Project/maul3d/compare/v1.8.5...v1.8.6) (2026-12-23)

In this release a voxel floor that is hollow below holds, carries and lets
go like a whole one.

**Snapshots of 1.8.5 are refused, as those of 1.8.4 were by 1.8.5.**
`m3World_Restore` answers `m3_errorVersion`, since this release may
continue one differently. That holds for the snapshot in a replay container
too: `m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.5 is read, but its steps are made again with
the new rules, so in a world with voxels it can end on another state,
without an error. The formats stay as they were. A game without voxels
gains nothing here and can stay on 1.8.5, whose snapshots it then keeps.

Results change in worlds where a body touches a voxel chunk. All others go
on as in 1.8.5.

In every release up to 1.8.5 a floor over cavities had contacts in the open
and inside the solid. Bodies on it sank, were thrown aside or stopped, and
past the end of a floor, or over a pit, some stood in the air.

### Known

- **A body buried in voxels leaves by the nearest open face, which can be
  the wrong one for a game.** In the lower half of a solid ground that is
  the underside, and beside a small cavity it is the cavity, where the body
  stays, as in 1.8.5. Look first whether a place is free before you put a
  body there.
- **A ball can be thrown up at the border of two chunks whose floor is
  hollow below.** Of 1,440 balls that went over such floors at 4 to 16 m/s
  22 hopped more than 3 cm, one of them 1.5 m. Of other bodies none did. In
  1.8.5 bodies of every kind were stopped or thrown up there, 4 of 10.
  ([#569](https://github.com/Rawframe-Project/maul3d/issues/569))
- **Bodies in craters and among stumps of voxels often do not fall
  asleep:** 540 of 1,920 were awake after 3 seconds, 834 in 1.8.5. A chunk
  gives a body one contact, from the box of cells it touches deepest.
  ([#531](https://github.com/Rawframe-Project/maul3d/issues/531))
- **A body wedged in a shaft can be pushed out through a bottom one cell
  thick,** as before: 3 of 7,680 bodies dropped on craters and stumps, 2 of
  7,680 in 1.8.5.
- **A capsule that touches an edge or a corner with its end gets a contact
  that points the wrong way, or none,** as in every release so far: about 3
  of 10 touches at a box or at voxels, and up to 1 of 10 at a mesh. At
  voxels it is 31.8 % in this release and was 31.6 %. A player's upright
  capsule can stop dead at the seam of two tiles at 0.5 to 1 m/s, a fast
  one can fly through a thin plate near its edge, and one laid across a
  beam can fall off.
  ([#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **Balls and capsules catch on the seams of a floor of tiles.** Over 20 m
  of boxes 1 m wide, at 0.5 to 20 m/s, 192 of 540 capsules were stopped,
  and balls kept 76 % of their speed. Of 400 small balls at 30 to 50 m/s 60
  lost more than half their speed on boxes and 114 on meshes side by side.
  One mesh, one height field or one large box in place of many tiles has no
  such seams.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- **A body that turns as it hits a solid can swing deep into it within one
  step.** One end touches, and the other comes around before the next
  contacts are found. Of 6,243 bodies that flew at posts, rails, wall ends
  and plates at up to 200 m/s, 74 went on into the solid, this way or for
  want of a contact: capsules, crates and planks, no ball.
  ([#558](https://github.com/Rawframe-Project/maul3d/issues/558))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100 thin
  coins, plates and casings does, seconds after it was thrown. Balls and
  cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A ball that rolls fast lies deep in the ground:** one of 10 cm radius
  37 mm at 20 m/s and 75 at 30. More substeps help. Where it lies deeper
  than half its radius it still loses way on a mesh or a height field: 10
  cm at 30 m/s, 20 cm at 50.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **A fast body that grazes a solid can go on over it,** since 1.8.5, when
  it hits it by less than a quarter of its thickness, measured from its
  middle to its nearest face, and no contact finds it: a ball of 50 cm
  radius that would touch a post by less than 12 cm. At the edge of a
  single mesh sheet it is half.
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m. Sphere
  and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind.**
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape of
  its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **A floor over cavities holds and lets go like a whole one.** A covered
  face of a box of cells reached a whole chunk far, however thin the solid
  behind it was. Now it reaches as far as the solid does, and a contact
  counts only on the surface of the cells.
  - Bodies that slide or roll over 20 m of floor at 0.5 to 16 m/s: over
    random cavities none of 360 is stopped, where 349 were, and over
    tunnels none, where 119 were.
  - Bodies set down at rest on such floors: none of 2,880 sinks or moves.
    It was 172 that sank and 690 that moved.
  - Pits 1 to 3 cells wide, also where chunks meet: 1 of 2,880 bodies that
    fit in does not come to lie on the bottom. It was 1,432, and most of
    them stayed above it.
  - Past a floor that ends at a deeper wall a body falls.
  - A step costs 3 % more over whole chunks and 5 % more over caves. An
    edit of one voxel costs 16 to 25 % less, since of the chunks around it
    only the faces toward it are made again. Creating a chunk costs 7 %
    less when it is whole, 22 % more with caves and 19 % more with cells
    empty at random. A chunk takes 10 KB more memory.

  ([#564](https://github.com/Rawframe-Project/maul3d/pull/564),
  [#560](https://github.com/Rawframe-Project/maul3d/issues/560),
  [#536](https://github.com/Rawframe-Project/maul3d/issues/536))
- **A body buried in voxels comes out whole.** Of 600 bodies set up to 5.6
  m deep into 12 m of whole chunks all lie on top after 12 seconds. In
  1.8.5 it was 387: 166 stayed inside, since the search for a way out ended
  at the chunk around the body, and 47 crates and planks stopped with their
  middle at the surface and fell asleep half in the ground.
  ([#568](https://github.com/Rawframe-Project/maul3d/pull/568),
  [#566](https://github.com/Rawframe-Project/maul3d/issues/566))
- **A soft body buried in voxels is pushed no farther than it has to be**
  where its way out leads toward -x, -y or -z.
  ([#568](https://github.com/Rawframe-Project/maul3d/pull/568))

## [1.8.5](https://github.com/Rawframe-Project/maul3d/compare/v1.8.4...v1.8.5) (2026-12-23)

In this release a fast body on a mesh or a height field gets as far as its
velocity says.

In 1.8.4 a fast ball on a mesh or a height field lagged far behind its own
velocity, since the edge of each next triangle stopped it for the rest of
the step, and a thin box pushed along a wall stood still for a step now and
then.

**One use loses by it, new in this release: small fast balls over a floor
of several meshes laid side by side.** Of 400 balls of 3 to 20 cm radius
that rolled at 30 to 50 m/s over meshes of 2 m, 114 lost more than half
their speed at the seams, where 1.8.4 has 68. On box tiles it is 60, and 75
in 1.8.4. Balls thrown flat at either floor keep 85 % of their speed on
average, 88 % in 1.8.4. On one mesh or one height field they get further
than before. If your ground is made of many small meshes and carries such
balls, join it into fewer meshes or stay on 1.8.4.
([#562](https://github.com/Rawframe-Project/maul3d/issues/562))

Also new is that a fast body which grazes a post or an edge by less than a
quarter of its thickness can go on over it, see Known.

Results change in worlds where a fast body rolls or slides on static
ground. All others go on as in 1.8.4.

The formats stay as they were, but 1.8.5 refuses to restore a snapshot
that 1.8.4 wrote, with `m3_errorVersion`, since it may continue one
differently. That holds for the snapshot in a replay container too:
`m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.4 is read, but its steps are made again
with the new rules, so in such a world it can end on another state,
without an error.

### Known

- **Bodies sink into a voxel floor that is hollow below, or are pushed
  aside on it,** as in every release since 0.1.0. On level floors with
  random cavities or tunnels under them 43 % of the bodies put down at
  rest were moved and 11 % sank; over one large room 5 % were moved and
  none sank. Whole ground holds them all. A way around for floors: give the
  top layer a chunk of its own, laid on the chunk with the cavities. Of
  2,880 bodies on such floors none moved or sank. Bodies that slide or roll
  over such a floor are stopped: 349 of 360 over random cavities.
  ([#560](https://github.com/Rawframe-Project/maul3d/issues/560),
  [#536](https://github.com/Rawframe-Project/maul3d/issues/536))
- **A capsule that touches an edge or a corner with its end gets a contact
  that points the wrong way, or none,** as in every release so far: about
  3 of 10 touches at a box or at voxels, and up to 1 of 10 at a mesh. A
  player's upright capsule can stop dead at the seam of two tiles at 0.5 to
  1 m/s, a fast one can fly through a thin plate near its edge, and one
  laid across a beam can fall off.
  ([#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **Balls and capsules catch on the seams of a floor of tiles.** Over 20 m
  of boxes 1 m wide, at 0.5 to 20 m/s, 192 of 540 capsules were stopped, as
  in 1.8.4, and balls kept 76 % of their speed, 74 % in 1.8.4. Of 400
  small balls at 30 to 50 m/s 60 lost more than half their speed on boxes,
  75 in 1.8.4, and 114 on meshes side by side, see above. One mesh, one
  height field or one large box in place of many tiles has no such seams.
  ([#562](https://github.com/Rawframe-Project/maul3d/issues/562))
- **A body that turns as it hits a solid can swing deep into it within one
  step.** One end touches, and the other comes around before the next
  contacts are found. Of 6,243 bodies that flew at posts, rails, wall ends
  and plates at up to 200 m/s, 74 went on into the solid, this way or for
  want of a contact: capsules, crates and planks, no ball. In 1.8.4 it was
  74 of 6,187.
  ([#558](https://github.com/Rawframe-Project/maul3d/issues/558))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100
  thin coins, plates and casings does, seconds after it was thrown, as in
  1.8.4. Balls and cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A ball that rolls fast lies deep in the ground**, as in 1.8.4: one of
  10 cm radius 37 mm at 20 m/s and 75 at 30. More substeps help. Where it
  lies deeper than half its radius it still loses way on a mesh or a
  height field: 10 cm at 30 m/s, 20 cm at 50.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **A fast body that grazes a solid can go on over it,** new in this
  release, when it hits it by less than a quarter of its thickness,
  measured from its middle to its nearest face, and no contact finds it: a
  ball of 50 cm radius that would touch a post by less than 12 cm. At the
  edge of a single mesh sheet it is half.
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m.
  Sphere and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind**,
  as in 1.8.4.
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape
  of its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **A fast body on a mesh or a height field covers the way of its
  velocity.** The sweep no longer stops a body that goes along the ground
  at the edge of the next triangle, cell or tile. The contact at a seam
  between two shapes still can, see Known. Balls of 10 cm to 1 m radius and
  a capsule on its side were rolled over meshes and height fields with
  cells of 2 to 50 cm at 2 to 50 m/s: 283 of 300 runs cover all their way,
  where 91 did, and some covered as little as 2 %. The other 17 are the
  balls that lie deep, named above.
  - A box 1 m wide along a wall, 3 to 80 cm thick, loses no step at 0.5 to
    5 m/s. Those of 20 cm and less lost up to 79 of 83 mm in a step.
  - What flies into the ground, a wall or a post is stopped as before, but
    for the grazing hits named above.
  - Balls that roll on a mesh or a height field cost 27 to 29 % less, and
    planks that slide there 45 to 48 % less. Planks that slide over box
    tiles cost 12 % more, 4.5 in place of 4.0 microseconds a step.

  ([#553](https://github.com/Rawframe-Project/maul3d/pull/553))

## [1.8.4](https://github.com/Rawframe-Project/maul3d/compare/v1.8.3...v1.8.4) (2026-12-22)

In this release every query finds a body where it is. Until now a ray, a
cast or an overlap right after a step could miss a body that moved fast in
it, so a shot across the front of a moving car went through, and a game
that rewinds its bodies to check a shot could miss what it had just moved.

Results change in worlds where something meets a fast body that it missed
before: a wheel, a soft body, an explosion, a character that is moved
between two steps, or one that rides a fast lift. All others go on as in
1.8.3.

The formats stay as they were, but 1.8.4 refuses to restore a snapshot
that 1.8.3 wrote, with `m3_errorVersion`, since it may continue one
differently. That holds for the snapshot in a replay container too:
`m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.3 is read, but its steps are made again
with the new rule, so where something meets a fast body it can end on
another state, without an error.

### Known

- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m.
  Sphere and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **A thin plate can fall through a sharp pit** of a height field or a
  mesh. In random pits up to 1 m deep in cells of 50 cm about 1 in 100
  thin coins, plates and casings does, seconds after it was thrown; in
  1.8.2 it was 1 in 5. Balls and cubes do not.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **A body stopped at a thin solid can go through it in the next step**, in
  this release as in 1.8.2 and 1.8.3. Of 6,187 that met posts, rails,
  wall ends and plates, 74 did, most of them capsules and no ball.
  ([#556](https://github.com/Rawframe-Project/maul3d/issues/556))
- **A ball that rolls fast lies deep in the ground**, as in 1.8.2: one of
  10 cm radius 37 mm at 20 m/s and 75 at 30. More substeps help.
  ([#554](https://github.com/Rawframe-Project/maul3d/issues/554))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind**,
  as in 1.8.3.
- **A fast body that rolls or slides on the ground covers only part of its
  way**, in this release as in every earlier one. A ball of 20 cm radius
  on a level mesh or height field with cells of 25 cm gets half as far as
  its velocity says at 10 m/s, and a quarter at 30. Its velocity and its
  height are right. It begins where a ball's travel and turning together
  make more than half its radius in a step, 3 m/s for this one at 60 steps
  a second, and is worse on finer ground. One large box and a plane are
  not affected. The next release is to mend it.
  ([#535](https://github.com/Rawframe-Project/maul3d/issues/535))
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape
  of its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **Queries find a body where it is after a step.** A small sphere at the
  top of a box 1 m high, and a ray 2 cm long through it, missed the box
  after half of all steps at 5 m/s and after every step from 10 m/s on.
  Now they miss it at no speed, tried up to 200 m/s, whether the body is
  kinematic or dynamic.
  - The same holds right after `m3Body_SetTransform`, after
    `m3Shape_SetSphere` and its like made a shape larger, and after a
    character's move or a new stance. No step is needed in between.
  - A character moved between two steps now also meets fast bodies that it
    missed before, and so do wheels, soft bodies and explosions.
  - It costs about 0.2 ms a step for 10,000 boxes that lie awake, 2 % of
    their step, on an Apple silicon Mac. Fast and sleeping bodies cost what
    they did.

  ([#551](https://github.com/Rawframe-Project/maul3d/pull/551))

## [1.8.3](https://github.com/Rawframe-Project/maul3d/compare/v1.8.2...v1.8.3) (2026-12-22)

This release keeps bodies on the ground. In 1.8.2 a small or thin body that
landed could sink through a height field, a mesh or a voxel floor seconds
later, a box on finely cut ground tilted or fell through, and one that
stood across a narrow trench was dragged aside. A character that walked
with a little gravity in its moves, as the guide shows it, stopped after a
quarter of a meter; others climbed walls and slopes over their limits, and
a trigger stopped them like a wall. These are mended; "Known" says what is
left. Bodies of several shapes that lie awake on a height field also cost
far less.

Results change in any world where a body with a hull, or a fast body,
touches a mesh, a height field, a voxel chunk or a thin static shape, and
for bodies of several shapes with a hull among them, and for soft bodies
on very fine ground, in every world with a character, and where a wheel
meets a trigger or a body lies beside a very wide box. Each entry below says
what moved.

A program that lists the source files itself needs `src/mesh_dense.c` and
`src/mesh_weld.c` too.

The formats stay as they were, but 1.8.3 refuses to restore a snapshot
that 1.8.2 wrote, with `m3_errorVersion`, since it may continue one
differently. That holds for the snapshot in a replay container too:
`m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.2 is read, but its steps are made again
with the new rules, so it can end on another state, without an error.

### Known

- **A ray, a cast or an overlap after a step can miss a body that moved
  fast in it**, in this release as in every earlier one. A short ray
  through the top of a box 1 m high that rises misses it after 10 of 20
  steps at 5 m/s and after all 20 at 10 m/s. The same goes for a body asked
  for right after `m3Body_SetTransform`, or right after `m3Shape_SetSphere`
  made it larger. A longer ray or a larger shape that also reaches the old
  place finds it, at its new one. The next release is to mend it.
  ([#543](https://github.com/Rawframe-Project/maul3d/issues/543))
- **A box cast can miss a wide floor.** Of casts of a box turned at random,
  1 in 1,000 misses a box floor 40 m wide, and 1 in 60 one of 200 m.
  Sphere and capsule casts did not in 300,000.
  ([#546](https://github.com/Rawframe-Project/maul3d/issues/546))
- **A thin coin can fall through a sharp pit of a height field.** Of 1,907
  small things thrown on a field that rises 30 cm within a cell of 50 cm,
  7 coins of 4 and 10 mm did, 2 to 3 seconds later; 1.8.2 lost 443 of
  1,422 there. On level fields, a mesh and voxels none of 6,000 did.
  ([#552](https://github.com/Rawframe-Project/maul3d/issues/552))
- **Small characters and thin skins can stop before a step they may take:**
  in random scenes 11 % of those with a radius under 10 cm, and 1.4 % of
  larger ones with a skin under 5 mm. On a plane shape a skin under 1 cm
  keeps up to 5 mm more than the skin, since a cast stops at a plane's
  surface and up to 5 mm inside any other.
- **A character stays where it is while a crate lies more than about 4 mm
  deep in it.** The crate is pushed out by itself where it has room;
  between the character and a wall it stays. Move the crate away. A much
  smaller stance, set with `m3Character_SetStance`, mostly helps too. With
  crates left around it a character is held far less often than in 1.8.2,
  but it can be in places where it was not: 41 of 3,000 random scenes.
- **A lift that rises faster than about 1.4 m/s leaves its rider behind**,
  as in 1.8.2.
- **A fast body that rolls or slides on the ground covers only part of its
  way**, in this release as in every earlier one. A ball of 20 cm radius
  on a level mesh or height field with cells of 25 cm gets half as far as
  its velocity says at 10 m/s, and a quarter at 30. Its velocity and its
  height are right. It begins where a ball's travel and turning together
  make more than half its radius in a step, 3 m/s for this one at 60 steps
  a second, and is worse on finer ground. One large box and a plane are
  not affected. The next release is to mend
  it. ([#535](https://github.com/Rawframe-Project/maul3d/issues/535))
- **A body in a groove of one mesh rocks and does not fall asleep.** It is
  held by one side after the other. Make each side of a V groove a shape
  of its own, two meshes or two boxes on one body, and it comes to rest.
  ([#539](https://github.com/Rawframe-Project/maul3d/issues/539))

### Fixed

- **A character walks on when its moves point slightly down.** With one
  step of gravity in each move, as in the guide's loop, it stuck to a box,
  a mesh, a height field or voxels at once; only a plane let it pass. It
  also gets through a lane hardly wider than itself. Of 4,000 random
  scenes with doors, lifts and crates, 1,470 still held the character in
  1.8.2 once those had gone away, 26 do now, and none does that did not
  before.
  - A character stands a skin above the ground, 2 cm by default, where it
    stood up to 1 cm in it before. It stops a skin before a crate, so a
    push can begin that much earlier.
  - A door slower than about 1.5 m/s pushes a character that makes moves
    ahead of it, where it passed it by.
  - A move on a height field takes 24 us instead of 19, on voxels 1.6
    instead of 1.0 and on a mesh about 31 instead of 47, on an Apple
    silicon Mac.

  ([#542](https://github.com/Rawframe-Project/maul3d/pull/542))
- **A character stands still on a slope it can stand on, and climbs what its
  limits allow and no more.** In 1.8.2 gravity in its moves slid it down
  such a slope, 4.8 m in 4 seconds on 30 degrees with 40 mm down in each
  move. A game that wants the slide needs a smaller `maxSlopeAngle`, or a
  sideways part in the move.
  - With a step height of 35 cm it got onto walls of 60 cm and up faces of
    75 degrees, and at 1 m/s up no step at all. Now steps up to
    `stepHeight` are climbed at any speed, and nothing over `stepHeight`
    or `maxSlopeAngle` is. A level whose way led over a wall that is too
    high needs a larger `stepHeight`.
  - This holds for crates too. A character with gravity in its moves steps
    onto a crate lower than `stepHeight` at any speed, where up to about
    1.1 m/s it pushed a light one before. Make a crate that is to be pushed
    higher than `stepHeight`, or give the character a lower `stepHeight`.
  - It walks along a gutter of two steep faces, which held it before.
  - Characters with a radius under 10 cm or a skin under 5 mm climb far
    better than before; see "Known" for what is left.

  ([#550](https://github.com/Rawframe-Project/maul3d/pull/550))
- **Characters, movers and wheels pass through triggers.** A trigger
  stopped a character like a wall, and one put around it held it for good.
  A character or a car that stood on a sensor needs a solid shape there
  now, and one that crouches in a trigger can stand up again. Other queries
  go on seeing sensors.
  ([#548](https://github.com/Rawframe-Project/maul3d/pull/548))
- **The distance between shapes holds beside a wide box.** For a capsule
  that lies level by a box 20 m wide it was meters off about once in 160
  times, so `m3World_CollideMover` did not see a wall the capsule touched,
  and `m3World_OverlapCapsule` missed a box it was in.
  ([#547](https://github.com/Rawframe-Project/maul3d/pull/547))
- **A body that landed stays in front of the ground.** Of small balls,
  coins, casings and crumbs thrown at height fields, a mesh and voxels at
  10 to 350 m/s, 1.8.2 lost 729 of 7,146, and 7 of 7,907 are lost now, all
  coins in sharp pits. The middle of each shape is held in front of static
  faces. A pair that a pre-solve callback refuses still passes, so one-way
  platforms work as before, and a body moves only along the axes it may
  move on. A ray at a voxel chunk takes 144 ns instead of 136 for it.
  ([#527](https://github.com/Rawframe-Project/maul3d/pull/527))
- **A body stands on ground however fine its triangles.** From about 60
  triangles under it a box on a mesh or a height field drifted and tilted,
  and at 400 it fell through. A soft body fell through cells of 1.2 cm.
  Now every triangle counts, and the order of a mesh's triangles no longer
  matters. Balls, and capsules up to 10 m/s, roll over fine ground without
  a hop.
  - Fine ground costs time: a box of 1 m takes about 36 us a step on 90
    triangles of a mesh, 20 in 1.8.2, and 105 on 400, on an Apple silicon
    Mac. Up to about 30 triangles the cost is as before. The guide says
    when to cut ground coarser, and `limits.md` what a server has to bound.

  ([#532](https://github.com/Rawframe-Project/maul3d/pull/532))
- **A box or a cylinder across a trench or a step stays where it stands.**
  It was dragged off, about half a meter even with friction. A sliver in a
  flat mesh did the same. A fast box now keeps more of its speed over a low
  curb: one that slides at 20 m/s without friction over a mesh curb of 20
  cm is 37 m past it after two seconds, 14 in 1.8.2.
  ([#528](https://github.com/Rawframe-Project/maul3d/pull/528))
- **A body of several shapes is swept only when it is fast.** A table, a
  dumbbell or a tree of hulls counted as fast even at rest. At a wall it
  could stand still for a step, and awake on a height field a table of 5
  boxes took 47 us a step, now 7, and a tree of 4 boxes 78, now 3.
  ([#534](https://github.com/Rawframe-Project/maul3d/pull/534))

## [1.8.2](https://github.com/Rawframe-Project/maul3d/compare/v1.8.1...v1.8.2) (2026-12-22)

This release mends rays that fell through the ground. A ray cast
straight down at whole meters lands exactly on the edges of a terrain's
cells, and in 1.8.1 about half of those went through a height field, and
about 1 in 100 through a large triangle mesh. Now every one of them hits.

Results change where such a ray slipped through, and by the last
rounding of a hit's fraction elsewhere on a mesh or a height field. The
wheels of vehicles and the ground check of characters cast such rays, so
a world with either can go on differently.

The formats stay as they were, but 1.8.2 refuses to restore a snapshot
that 1.8.1 wrote, with `m3_errorVersion`, since it may continue one
differently. That holds for the snapshot in a replay container too:
`m3DecodeReplay` reads the container, and restoring its snapshot is
refused.

A journal tape of 1.8.1 is read, but its steps are made again with the
new rays: in a world with a vehicle or a character on a mesh or a height
field it can end on another state, without an error.

### Fixed

- **A ray that meets an edge or a corner hits one of the faces there.**
  Each triangle used to round the ray's point by itself, so two that
  share an edge could both refuse it, and a height field looked at the
  cells on one side of the edge only. The same went for the border of two
  height fields, and of two voxel chunks on turned bodies.
  - A hole stays open. A ray exactly on a hole's edge meets the ground
    beside it.
  - A mesh triangle without area, as exporters write to close a
    junction, lets the faces beside it answer.
  - Between two triangle meshes side by side, turned ones above all, a
    ray can still pass by a rounding. Make one mesh of ground that has to
    be closed.

  A short ray straight down costs a little more: 147 ns instead of 128 on
  a height field, 148 instead of 91 on a mesh and 127 instead of 93 on a
  voxel chunk, on an Apple silicon Mac. A long level one costs far less,
  since rays now try only what lies along them: over 40 cells, 0.5 us
  instead of 11 on a height field and 1.5 instead of 22 on a mesh.
  ([#521](https://github.com/Rawframe-Project/maul3d/pull/521))

## [1.8.1](https://github.com/Rawframe-Project/maul3d/compare/v1.8.0...v1.8.1) (2026-12-22)

This release makes worlds with many voxel chunks load much faster, and
places a chunk correctly wherever its offset or a move puts it. Making
1,000 chunks takes 22 ms instead of 604 ms on an Apple silicon Mac, and
the more chunks a world has, the more it gains.

Results change only in worlds with a voxel chunk that has an offset on
its body, that `m3Body_SetTransform` moved, or that shares its place
with another.

The formats stay as they were, but 1.8.1 refuses to restore a snapshot
that 1.8.0 wrote, with `m3_errorVersion`, since it may continue one
differently. That holds for the snapshot in a replay container too:
`m3DecodeReplay` reads the container, and restoring its snapshot is
refused. A journal tape of 1.8.0 is read.

### Changed

- **Making or destroying a voxel chunk no longer compares every two
  chunks in the world.** The time to build a level grew with the cube of
  its chunks. Now a level of 4,000 chunks builds in 0.16 s. Two calls
  cost a little more. Moving a chunk's body with `m3Body_SetTransform`
  takes 0.019 ms instead of 0.001 ms among 1,000 chunks, since it now
  finds the chunk's new welds. An edit among 4,000 chunks takes 0.010 ms
  instead of 0.007 ms.
  ([#515](https://github.com/Rawframe-Project/maul3d/pull/515))

### Fixed

- **A voxel chunk's offset on its body counts everywhere.** For a chunk
  with a `localPosition` or `localRotation` in its def, three places
  used the body's pose alone:
  - An edit woke the bodies near the wrong place, so a body asleep on
    cleared cells stayed in the air.
  - `m3FragmentEvent.worldCenter` was off by the offset.
  - Chunks side by side on one body did not weld, and chunks that their
    offsets hold apart could weld, which hid faces.

  A level's chunks can now share one body, wherever it stands. The cell
  size must be one whose multiples a float holds exactly, such as 1, 0.5
  or 0.25 m; with one such as 0.1 m, give each chunk a body of its own.
  ([#515](https://github.com/Rawframe-Project/maul3d/pull/515))
- **A chunk that `m3Body_SetTransform` moves welds anew where it lands.**
  It kept the welds of the place it left, and a restored world did not,
  so the two could go on differently. The same went for chunks that
  stand in one place, where an edit or a new neighbor reached only one
  of them.
  ([#515](https://github.com/Rawframe-Project/maul3d/pull/515))

## [1.8.0](https://github.com/Rawframe-Project/maul3d/compare/v1.7.0...v1.8.0) (2026-12-22)

This release joins neighboring height fields into one ground, and finds
shapes that an offset or a turned body used to hide. Steps, casts and
overlaps give different results in worlds with such shapes. The snapshot,
tape and container formats stay as they were.

Coming from 1.4.1:

- Rebuild against the 1.8 headers, and update the C# and Godot bindings
  with the library. `m3CreateWorld` refuses a def from other minor
  headers. `m3CastHit` has a new field `material` and is 56 bytes
  instead of 48, and `m3GenericJointDef` has four new arrays; code that
  fills either one positionally changes. No function was removed.
- Snapshots, tapes and containers that 1.4.x wrote are refused with
  `m3_errorVersion`. Take new ones.
- Recorded results move: worlds that change static shapes or bodies near
  sleeping ones since 1.4.2, soft bodies in a gusting wind and worlds
  that overflow their frozen pair buffer since 1.5.0, closest casts and
  character moves since 1.6.0, and what this release lists below.
- A terrain made of `m3CreateHeightFieldShape` tiles needs no mesh in
  its place any more: holes and materials came in 1.5.0, and seams, moved
  tiles and turned tiles work from this release.

### Added

- **Bodies cross the seams between height fields without a bump.** Where
  two neighboring height fields have their border samples on each other,
  within 5 mm, the ground goes on from one into the other. Bodies,
  characters and wheels cross a flat seam as they cross the inside of
  one field, a ridge along a seam still collides, and one of the two
  fields holds a body at every place beside the seam. A height field
  needs the same cell size as its neighbors for this, and no other
  setup: the fields may be on one body or on several and turned against
  each other. A border beside other cells, a hole, a step or a field
  the body does not collide with stays a rim. An awake box on a seam
  costs 3 to 4 microseconds more a step, an awake box anywhere on a
  height field 1.7% more instructions, and a sleeping one nothing.
  ([#513](https://github.com/Rawframe-Project/maul3d/pull/513))

### Changed

- **1.8.0 refuses snapshots, tapes and containers from 1.7.x.** All
  three formats carry `M3_ABI_VERSION`, which now names 1.8, so 1.8.0
  refuses a snapshot, tape or container that 1.7.x wrote with
  `m3_errorVersion`, and `m3CreateWorld` refuses a def from 1.7
  headers the same way: rebuild against the 1.8 headers. The shared
  library's `SOVERSION` is `1.8`.
- **A closest shape cast skips a box it cannot reach.** Before it works
  out where the shape would touch a box, a cast tests its path against
  the box in the box's own frame, and skips one it enters only past its
  best hit so far. It also asks once, not twice, whether a shape is a
  box. In 10,000 settled boxes a sphere cast takes 9,215 instructions
  instead of 9,943.
  ([#499](https://github.com/Rawframe-Project/maul3d/pull/499),
  [#501](https://github.com/Rawframe-Project/maul3d/pull/501))
- **The step sorts its pairs faster.** It sorts the pair table with a
  radix sort instead of the C library's `qsort`. A step takes 1.0% fewer
  instructions for a pyramid of 1,240 boxes, 1.3% fewer for 160 ragdolls
  and 2.6% fewer for 10,000 boxes settling to sleep.
  ([#505](https://github.com/Rawframe-Project/maul3d/pull/505))

### Fixed

- **A height field is found where its shape and body put it.** A native
  height field moved by its def's `localPosition`, turned by its
  `localRotation`, or on a turned body, was missed by contacts, casts,
  overlaps and movers, because its bounds followed only the body's
  position. A voxel chunk with an offset collides where it is, but
  still wakes, fragments and welds by its body's place
  ([#514](https://github.com/Rawframe-Project/maul3d/issues/514)).
  ([#512](https://github.com/Rawframe-Project/maul3d/pull/512))
- **A shape cast strikes a convex shape where its offset puts it.** The
  closest shape casts, `m3World_CastMover` and `m3Character_Move` tested
  a sphere, capsule, box or hull at its body's pose and ignored the
  shape's own offset, so a compound body's parts were missed or struck
  in the wrong place. Riders of a moving floor use the same casts.
  ([#512](https://github.com/Rawframe-Project/maul3d/pull/512))
- **Overlaps reach every triangle of a mesh or height field.**
  `m3World_OverlapSphere` measured to the triangles' corners only, so a
  small sphere on the middle of a large triangle was not reported, and
  overlaps of any shape looked at the first 256 cells of a height field
  that they covered. Both now test every triangle in reach.
  ([#512](https://github.com/Rawframe-Project/maul3d/pull/512))
- **The step no longer allocates through `qsort`.** The GNU C library's
  `qsort` takes its buffer from `malloc` for a list past a kilobyte, so a
  step with that many pairs reached the C heap, whatever allocator the
  world's def named. The sort's buffer now comes from the scratch the
  world takes when it is created.
  ([#505](https://github.com/Rawframe-Project/maul3d/pull/505))

## [1.7.0](https://github.com/Rawframe-Project/maul3d/compare/v1.6.0...v1.7.0) (2026-12-05)

This release changes where some shape casts stop, so casts, characters
and the riders of moving floors can give slightly different results.
The snapshot, tape and container formats stay as they were.

### Changed

- **1.7.0 refuses snapshots, tapes and containers from 1.6.x.** All
  three formats carry `M3_ABI_VERSION`, which now names 1.7, so 1.7.0
  refuses a snapshot, tape or container that 1.6.x wrote with
  `m3_errorVersion`, and `m3CreateWorld` refuses a def from 1.6
  headers the same way: rebuild against the 1.7 headers. The shared
  library's `SOVERSION` is `1.7`.
- **A shape cast picks a box's corner by the signs of its direction.**
  When a cast meets a box, its GJK ray cast takes the box's support
  corner from the signs of the direction instead of scanning all eight
  corners. Where a sign is zero it takes the lowest of the tied
  corners, as the scan did. The two differ only where rounding makes
  two corners' dot products tie or cross, so a cast's fraction or
  normal can change in its last bits. In 10,000 settled boxes, about
  one time of impact in 36 changed, and none changed between a hit, a
  miss and a start overlap. This covers the closest casts,
  `m3World_CastMover`, `m3Character_Move` and `m3Character_SetStance`;
  contacts and continuous collision keep the scan. With the other work
  on the cast, a sphere cast there takes 9,943 instructions instead of
  10,939.
  ([#498](https://github.com/Rawframe-Project/maul3d/pull/498))
- **A closest shape cast walks the broadphase tree with less work.**
  The sweep sets up its path once, so each box it tests costs a few
  loads, and a cast's time of impact takes only the rotation it needs.
  In 10,000 settled boxes a sphere cast takes 10,918 instructions
  instead of 11,921. Results do not change.
  ([#494](https://github.com/Rawframe-Project/maul3d/pull/494))

### Fixed

- **A shape cast onto a wide box stops at the target.** On a box or
  hull whose corners lie tens of metres away, a cast could stop up to a
  few millimetres short of its target distance, more than its quarter
  slop of tolerance: a sphere cast onto a floor 200 m wide stopped
  1.7 mm short. The cast ended once GJK had settled with its support
  plane within the target, and that plane's bound loses rounding in
  proportion to the size of the shapes. Now a cast whose GJK has
  settled with the gap still past the target and the tolerance advances
  by that gap, as continuous collision advances by the distance. So too
  at the start: a cast whose shapes start apart by more than that no
  longer reports a start overlap there, and goes on to hit or miss.
  ([#497](https://github.com/Rawframe-Project/maul3d/pull/497))

## [1.6.0](https://github.com/Rawframe-Project/maul3d/compare/v1.5.0...v1.6.0) (2026-12-04)

This release changes where shape casts stop, so casts, characters and
the riders of moving floors give slightly different results. The
snapshot, tape and container formats stay as they were.

### Changed

- **1.6.0 refuses snapshots, tapes and containers from 1.5.x.** All
  three formats carry `M3_ABI_VERSION`, which now names 1.6, so 1.6.0
  refuses a snapshot, tape or container that 1.5.x wrote with
  `m3_errorVersion`, and `m3CreateWorld` refuses a def from 1.5
  headers the same way: rebuild against the 1.6 headers. The shared
  library's `SOVERSION` is `1.6`.
- **Shape casts stop by a GJK ray cast.** A shape cast now runs one
  GJK whose simplex carries over as it advances, against the shapes'
  Minkowski sum, instead of advancing by the gap and starting GJK over
  at each step. This covers `m3World_CastSphereClosest`,
  `m3World_CastBoxClosest`, `m3World_CastCapsuleClosest`,
  `m3World_CastHullClosest`, `m3World_CastMover`, `m3Character_Move`
  and `m3Character_SetStance`. A hit now stops with the shapes the
  target distance apart, where it could stop up to a quarter of a
  linear slop short of it, and its normal is the gap's direction there.
  So a cast's fraction, a character's walk and a rider carried by a
  moving floor change in their last bits. Continuous collision keeps
  its advance. In 10,000 settled boxes a sphere cast takes 11,921
  instructions instead of 17,597.
  ([#492](https://github.com/Rawframe-Project/maul3d/pull/492))

## [1.5.0](https://github.com/Rawframe-Project/maul3d/compare/v1.4.3...v1.5.0) (2026-12-04)

This release changes the snapshot format to 12 and the journal format
to 12, so it reads only snapshots and tapes that it writes itself.

### Added

- **Soft limits on the generic joint.**
  `m3GenericJoint_SetLimitSoftness` gives a limited axis a spring for
  its limit: past its bound the axis
  is pushed back as a spring of that frequency and damping ratio, and
  inside its range it is free. A frequency of 0 is a rigid limit, as
  every limit was before. `m3GenericJoint_GetLimitHertz` and
  `m3GenericJoint_GetLimitDampingRatio` read the values back, and
  `m3GenericJointDef` sets them at create. Only a limited axis takes
  one. No existing joint steps differently.
  ([#486](https://github.com/Rawframe-Project/maul3d/pull/486))
- **The wind pushes rigid bodies and reads back.**
  `m3World_SetWindDrag` gives the wind a pull on rigid bodies: each
  awake dynamic body's velocity is drawn toward the wind's at a rate of
  the drag times the body's area over its mass, so a light, broad body
  drifts and a dense one barely moves, and none passes the wind's
  speed. A body's area
  comes from its shapes. The drag is 0 by default, so rigid bodies feel
  no wind until a game sets one, and the wind wakes no sleeping body.
  `m3World_GetWindDrag` reads the drag back, `m3World_GetWind` the
  wind's direction, speed and gust, and `m3World_GetWindVelocity` the
  gusting velocity the next step blows toward, for foliage, cloth or
  particles drawn with the physics' own wind. Rigid bodies and soft
  particles now take the same gust in a step: soft particles in a
  gusting wind feel each gust one step earlier than in 1.4.x, and a
  steady wind steps as before.
  ([#487](https://github.com/Rawframe-Project/maul3d/pull/487))
- **Height fields take holes and material groups.**
  `m3HeightFieldShape_SetMaterials` paints a height field with up to 8
  surface materials and one byte per cell: a material group, or
  `M3_HEIGHTFIELD_HOLE` to leave the cell open. A hole gives nothing to
  contacts, rays, casts, overlaps, characters or soft bodies, so a
  terrain can have a cave mouth without becoming a triangle mesh. A
  painted cell's contacts take its group's friction, restitution,
  rolling resistance and surface velocity, and a cast hit reports the
  group in `m3CastHit.material`. Painting wakes the bodies resting on
  the field. A height field starts unpainted, and an unpainted one
  steps as before.
  ([#488](https://github.com/Rawframe-Project/maul3d/pull/488))
- **A cast hit names the mesh material it struck.** `m3CastHit` gains
  `material`: the material group of the mesh triangle a ray, an
  all-hits ray or a shape cast struck, as `m3MeshShape_SetMaterials`
  painted it, or the group of the height field cell it struck, and 0 on
  a shape with no paint. A game can tell grass from rock on one terrain
  for a footstep or an impact. The struct grows
  from 48 to 56 bytes; code that fills one positionally adds the field.
  ([#485](https://github.com/Rawframe-Project/maul3d/pull/485))

### Fixed

- **A full frozen buffer keeps the same pairs whatever the broadphase
  tree's shape.** The buffer holds the pairs between shapes on static
  or sleeping bodies. When it was full, a freeze dropped whichever pair
  it met last, in the tree's order. So a world whose tree had been
  rebuilt, which the documentation says changes no result, could keep
  other pairs and step differently. A full buffer now keeps the lowest
  keys, as the pair table does. A world that overflows its frozen
  buffer steps differently from 1.4.x, and `pairsDropped` no longer
  counts a pair a full buffer already holds. A world that never fills
  it steps as before.
  ([#479](https://github.com/Rawframe-Project/maul3d/pull/479))

### Changed

- **The broadphase tree rebuilds itself as it wears.** The tree counts
  the leaves inserted, moved or removed since its last rebuild. Once
  that count reaches its leaf count, a step rebuilds it as a balanced
  tree, so a world built one shape at a time rebuilds on its first step
  and a world at rest never does. In 10,000 settled boxes, a
  closest-hit ray takes 2,883 instructions instead of 12,493 and a
  sphere cast 20,000 instead of 31,884, while a step costs what it did.
  The tree's shape changes no result, and no world hash moves; the
  count is snapshot state, so a restored world rebuilds on the same
  step.
  ([#477](https://github.com/Rawframe-Project/maul3d/pull/477))
- **A closest shape cast tests only the shapes it could reach first.**
  `m3World_CastSphereClosest`, `m3World_CastBoxClosest`,
  `m3World_CastCapsuleClosest` and `m3World_CastHullClosest` walk the
  broadphase tree nearest first and stop short of any part they would
  reach only after the hit they hold. And a cast's time of impact
  no longer turns its rotations again at every step of its advance. In
  10,000 settled boxes a sphere cast takes 17,597 instructions instead
  of 20,000. Results do not change: every cast answers as testing every
  shape did, and no golden value moves.
  ([#490](https://github.com/Rawframe-Project/maul3d/pull/490))

## [1.4.3](https://github.com/Rawframe-Project/maul3d/compare/v1.4.2...v1.4.3) (2026-11-29)

### Changed

- **A step hands its host two tasks instead of a few hundred.** The
  solver's substeps now run as one task: each range the host runs
  joins the others in working through the substeps' stages in order,
  the joints and the integration included, and a range that finds
  every part of a stage taken spins until the stage ends. It never
  waits for a range that has not started, so any schedule finishes,
  the ranges run inside `enqueueTask` or `finishTask` included. On a
  job system that wakes a thread for each job, such as Jolt Physics'
  `JobSystemThreadPool`, a step at eight threads takes 4.8 ms instead
  of 31.7 ms in a pyramid of 1,240 boxes, and 9.1 ms instead of
  27.5 ms for 160 ragdolls. Results do not change: no golden value
  moves, and the snapshot, tape and container formats stay as they
  were.
  ([#475](https://github.com/Rawframe-Project/maul3d/pull/475))

## [1.4.2](https://github.com/Rawframe-Project/maul3d/compare/v1.4.1...v1.4.2) (2026-11-29)

### Fixed

- **A restored world keeps the pairs of resting bodies that the world it
  was taken of has.** A pair of two shapes on static or sleeping bodies
  is found when a body falls asleep, and a restore finds such pairs
  afresh. A shape created on a static body, a static shape's new
  filter, a static body moved, enabled or disabled, and a body turned
  static made or broke such pairs without waking the sleeping bodies or
  recording the pairs, so a restored world's pairs could differ from
  those of the world it was taken of, and the two went on differently.
  Each of these now wakes every sleeping body the static shapes overlap
  (every sleeping body, for a plane), as `m3Body_SetTransform` and the
  other writers already promised for the bodies around them. A shape
  created on a sleeping body records its pairs at once and leaves the
  body asleep. No golden value moves.
  ([#473](https://github.com/Rawframe-Project/maul3d/pull/473))
- **Restore holds a character's capsule to its stance.** A character's
  capsule is written only by its create and by `m3Character_SetStance`:
  upright on the body's center, not a sensor, from its half height and
  radius. `m3World_Restore` took a snapshot whose capsule was a sensor
  or differed from those values, a world no call could build. Restore
  now refuses such a snapshot with `m3_errorFormat` and leaves the
  world as it was. No snapshot the library writes is refused, and no
  result changes.
  ([#462](https://github.com/Rawframe-Project/maul3d/pull/462))

### Changed

- **Resting pairs keep their contacts instead of rebuilding them.** A
  pair whose two bodies have sat still, static or asleep at the same
  pose, through two narrowphase passes keeps its manifold, since a
  rebuild would give the same bits. A field of 10,000 settling boxes
  takes 136 million instructions a step instead of 237 million (Jolt
  Physics takes 30 million). Results do not change: no golden value
  moves, and the snapshot, tape and container formats stay as they
  were.
  ([#471](https://github.com/Rawframe-Project/maul3d/pull/471))

## [1.4.1](https://github.com/Rawframe-Project/maul3d/compare/v1.4.0...v1.4.1) (2026-11-28)

### Fixed

- **Restore refuses reverse gear on a drivetrain with no reverse ratio.**
  `m3Vehicle_SetGear` refuses reverse (-1) while the drivetrain's
  `reverseRatio` is 0, and replay holds the same rule, but
  `m3World_Restore` took a snapshot of such a vehicle in reverse, so a
  restored world could hold a gear that reading back and setting again
  refuses. Restore now refuses such a snapshot with `m3_errorFormat`
  and leaves the world as it was. No snapshot the library writes is
  refused, and no result changes.
  ([#458](https://github.com/Rawframe-Project/maul3d/pull/458))

## [1.4.0](https://github.com/Rawframe-Project/maul3d/compare/v1.3.0...v1.4.0) (2026-11-28)

### Changed

- **1.4.0 refuses snapshots, tapes and containers from 1.3.x.** The
  snapshot moves to format 8 and the journal tape to format 9, since
  they now carry each body's dominance, and all three formats carry
  `M3_ABI_VERSION`, which now names 1.4. 1.4.0 refuses a snapshot,
  tape or container that 1.3.x wrote with `m3_errorVersion`, and
  `m3CreateWorld` refuses a def from 1.3 headers the same way: rebuild
  against the 1.4 headers. The shared library's `SOVERSION` is `1.4`.
  No result of a world built by the API changes.

### Added

- **Contact dominance.** In a contact between two dynamic bodies both
  were pushed by their masses, so a game could not make a body that a
  crowd of lighter ones never shoves without changing how it falls,
  jumps and swings on joints. `m3Body_SetDominance` and
  `m3Body_GetDominance`, and `m3BodyDef.dominance` (an `int8_t` at the
  end of the def, 0 by default), give each body a rank: in a contact
  between two dynamic bodies of different dominance, the higher side
  acts as if it were static toward the lower one, and static and
  kinematic bodies outrank every dynamic body. Joints, sensors and
  queries are unaffected, and bodies of equal dominance push each other
  exactly as before. maul2d has the same contract.
  ([#455](https://github.com/Rawframe-Project/maul3d/pull/455))

## [1.3.0](https://github.com/Rawframe-Project/maul3d/compare/v1.2.1...v1.3.0) (2026-11-28)

### Changed

- **1.3.0 refuses snapshots, tapes and containers from 1.2.x.** The
  snapshot moves to format 7 and the journal tape to format 8, since
  they now carry the generic joint's springs, and all three formats
  carry `M3_ABI_VERSION`, which now names 1.3. 1.3.0 refuses a
  snapshot, tape or container that 1.2.x wrote with `m3_errorVersion`,
  and `m3CreateWorld` refuses a def from 1.2 headers the same way:
  rebuild against the 1.3 headers. The shared library's `SOVERSION` is
  `1.3`. No result of a world built by the API changes.

### Added

- **A drive spring on each axis of the generic joint.** The generic
  joint could lock, free or limit each of its six axes and drive one
  with its motor, but had no spring, so a torsion spring, a springy
  slider or a soft limit took a second joint. Each free or limited axis
  can now carry a spring that pulls it toward a target, with the axis
  numbered as `motorAxis` is (0 to 2 linear, 3 to 5 angular):
  `m3GenericJoint_EnableSpring`, `m3GenericJoint_SetSpringHertz`,
  `m3GenericJoint_SetSpringDampingRatio` and `m3GenericJoint_SetTarget`
  (meters along a linear axis, radians in [-pi, pi] about an angular
  one), each read back by its `Get` or `Is` twin, and the same values
  as arrays at the end of `m3GenericJointDef`, off by default. Any
  linear axis may carry a spring; at most one angular axis may, under
  the rule a limited angular axis follows. A locked axis refuses one,
  and a spring on the motor's axis shares the motor's budget while the
  motor is on. Restore and replay hold the springs to the setters'
  rules. A generic joint without a spring steps exactly as before.
  ([#453](https://github.com/Rawframe-Project/maul3d/pull/453))

## [1.2.1](https://github.com/Rawframe-Project/maul3d/compare/v1.2.0...v1.2.1) (2026-11-28)

### Fixed

- **Restore and replay refuse a capsule whose points meet.** A capsule
  whose two points meet is a sphere, and `m3CreateCapsuleShape` and
  `m3Shape_SetCapsule` refuse one with `m3_errorInvalid`; only a
  character's own capsule may have zero height, as its stance. Replay
  took such a capsule in a journal's shape create, and
  `m3World_Restore` took one on any body, so a restored or replayed
  world could hold a capsule that reading back and setting again
  refuses. Replay now refuses such a journal and restore such a
  snapshot with `m3_errorFormat`, leaving the world as it was, unless
  the capsule is a live character's. No snapshot or journal the library
  writes is refused, and no result changes.
  ([#449](https://github.com/Rawframe-Project/maul3d/pull/449))

## [1.2.0](https://github.com/Rawframe-Project/maul3d/compare/v1.1.1...v1.2.0) (2026-11-28)

### Added

- **A joint's anchors and frames read back.** A joint def's anchors and
  axes, and a pulley's ground anchors, could be set but not read, so a
  host that wanted them later had to keep its own copy.
  `m3Joint_GetLocalAnchors` reads both anchors as the def gave them
  (zero on a gear or filter joint, whose def has none).
  `m3Joint_GetLocalFrames` reads both joint frames as create built
  them: on most types each frame's z axis is the def's axis,
  normalized, and `joint.h` says what the frames are on a wheel, a weld,
  a servo and a joint without axes. `m3PulleyJoint_GetGroundAnchors`
  reads a pulley's world points. A stale id reads zero anchors, identity
  frames and origin ground anchors and counts one misuse, as does a
  ground anchor read on a joint that is not a pulley.
  ([#432](https://github.com/Rawframe-Project/maul3d/pull/432))
- **A joint's spring target reads back.**
  `m3RevoluteJoint_GetTargetAngle`, `m3Joint_GetTargetTranslation` (a
  prismatic or wheel joint) and `m3SphericalJoint_GetTargetRotation`
  return the target as its setter stored it: 0, or the identity
  rotation, until one is set. Another joint type or a stale id reads
  that default and counts one misuse.
  ([#438](https://github.com/Rawframe-Project/maul3d/pull/438))
- **Every shape's geometry reads back.** `m3Shape_GetSphere`,
  `m3Shape_GetCapsule` and `m3Shape_GetPlane` return the geometry as
  create or a setter stored it, a plane with its normal normalized.
  `m3Shape_GetLocalPose` reads a shape's offset and rotation from its
  body. `m3HullShape_GetVertices` lists a hull's vertices, a box's and a
  cylinder's included. `m3MeshShape_GetVertices` and
  `m3MeshShape_GetIndices` list a mesh as create took it, and
  `m3HeightFieldShape_GetHeights` lists a height field's samples with
  its grid size and cell size. `m3VoxelChunkShape_GetVoxels` reads a
  chunk's 4096 fills and payloads after its edits, with its cell size,
  and returns the occupied count. The list readers take a caller buffer
  and its capacity and return the total, as `m3Body_GetShapes` does: a
  null buffer with capacity 0 measures. Another kind of shape or a stale
  id reads the null values and counts one misuse.
  ([#433](https://github.com/Rawframe-Project/maul3d/pull/433),
  [#441](https://github.com/Rawframe-Project/maul3d/pull/441))

With these, the joint anchors, frames and targets and the shape
geometry that could only be set now read back ([#364](https://github.com/Rawframe-Project/maul3d/issues/364)).
Each reader only adds a function; nothing that exists changes.

### Fixed

- **A closest shape cast keeps a hit tied with the best.** `m3CastHit`
  says ties break to the lower shape index, but
  `m3World_CastSphereClosest`, `m3World_CastCapsuleClosest`,
  `m3World_CastBoxClosest` and `m3World_CastHullClosest` dropped a shape the cast reached at exactly the
  best fraction so far, so the higher index could win. The tie now
  reaches the rule. A cast with no exact tie reports what it did before,
  and the step, continuous collision and every golden hash stay the
  same.
  ([#444](https://github.com/Rawframe-Project/maul3d/pull/444))
- **Restore refuses a spherical joint target its setter refuses.**
  `m3SphericalJoint_SetTargetRotation` takes a target whose squared
  length is in [0.99, 1.01], and journal replay holds the same rule, but
  `m3World_Restore` took one in the looser band it keeps for poses, so a
  restored world could hold a target that reading back and setting
  again refuses. Restore now refuses such a snapshot with
  `m3_errorFormat` and leaves the world as it was.
  ([#431](https://github.com/Rawframe-Project/maul3d/pull/431))
- **Restore and replay refuse a joint value its type does not have.**
  Each joint type's def has only the fields that type reads, and every
  setter refuses a part the type does not have, but restore took a
  snapshot with a value in an unused slot (a third break or spring
  value, a cone angle on a hinge, a motor flag on a ball joint and
  more), and replay took a forged create with fields the type's def
  has none of. Such a world hashed differently from one that steps the
  same way. Restore now refuses such a snapshot and replay such a
  journal with `m3_errorFormat`, leaving the world as it was.
  ([#435](https://github.com/Rawframe-Project/maul3d/pull/435))
- **Replay refuses a limit flag on a servo.** A motor joint keeps its
  force and torque budgets where other joints keep a limit, and its
  journal record carries the limit switch, which no call turns on for a
  servo. Replay took the switch on, so the replayed world's own
  snapshot would not restore. Replay now refuses such a journal with
  `m3_errorFormat`.
  ([#442](https://github.com/Rawframe-Project/maul3d/pull/442))

No snapshot or journal the library writes is refused by these fixes.

## [1.1.1](https://github.com/Rawframe-Project/maul3d/compare/v1.1.0...v1.1.1) (2026-11-08)

### Fixed

- **Restore refuses a mesh with fewer than 3 vertices.**
  `m3CreateMeshShape`, and a mesh create that `m3World_ReplayJournal`
  replays, refuse a mesh of 1 or 2 vertices with `m3_errorInvalid`, but
  `m3World_Restore` took one from a snapshot and the restored world
  stepped with it. Restore now refuses such a mesh with
  `m3_errorFormat` and leaves the world as it was. No snapshot the
  library writes is refused.
  ([#423](https://github.com/Rawframe-Project/maul3d/pull/423))
- **Restore refuses static geometry on a moving body, and a voxel
  sensor.** A plane, mesh, height field or voxel chunk lives only on a
  static body: create puts it there, and `m3Body_SetType` refuses to
  make that body kinematic or dynamic. A voxel chunk is never a sensor,
  since its create refuses a sensor def. Restore checked neither rule,
  so a restored world could step a kinematic body that carried static
  geometry, or a voxel chunk that sensed and blocked nothing. Restore
  now refuses both with `m3_errorFormat` and leaves the world as it
  was. Mesh, height field and plane sensors stay legal, and no snapshot
  the library writes is refused.
  ([#425](https://github.com/Rawframe-Project/maul3d/pull/425))

## [1.1.0](https://github.com/Rawframe-Project/maul3d/compare/v1.0.5...v1.1.0) (2026-11-05)

### Changed

- **1.1.0 refuses snapshots, tapes and containers from 1.0.x.** The
  snapshot keeps format 6, the journal tape format 7 and the replay
  container format 4, but they carry `M3_ABI_VERSION`, which now names
  1.1, so 1.1.0 refuses a snapshot, tape or container that 1.0.x wrote
  with `m3_errorVersion`. `m3CreateWorld` refuses a def from 1.0
  headers the same way: rebuild against the 1.1 headers. The shared
  library's `SOVERSION` is `1.1`.
- **A blast inside a shape pushes its body toward its centre of mass.**
  When the blast of `m3World_Explode` lay inside a shape, its rounding
  included, the body was pushed from the blast toward a point of that
  shape, with the impulse applied there. That point was a sphere's centre,
  the middle of a capsule's segment, or the average of a hull's
  vertices. A lopsided hull, or a body with several shapes, therefore
  spun for no physical reason. A blast exactly at that point pushed
  along the shape's own x axis. Now the push runs from the blast to the
  body's centre of mass, as maul2d's does, so it spins nothing, and a
  blast at the centre of mass itself pushes nothing; the body still
  wakes. `m3World_Explode`, and a replay of a journaled explosion, can
  give a different velocity to a body one of whose shapes holds the
  blast. A shape the blast is outside of is pushed as before.
  ([#418](https://github.com/Rawframe-Project/maul3d/pull/418))

### Fixed

- **A mesh create no longer takes seconds on a fan.** The edge flags a
  mesh bakes on create found each edge's neighbor by scanning every
  triangle around one of its vertices, so a fan of triangles around one
  vertex took time quadratic in its size: about 5.4 s for 65533
  triangles. The bake now takes time linear in the mesh, about 0.025 s
  for the same fan, and gives the same flags byte for byte, so no
  contact or result changes. The same holds for a mesh create that
  `m3World_ReplayJournal` replays.
  ([#413](https://github.com/Rawframe-Project/maul3d/pull/413))
- **Restore refuses a voxel chunk whose cells disagree.** An occupied
  cell always has a fill of 1 to 255, and an empty cell has fill 0 and
  payload 0. `m3World_Restore` refused neither an occupied cell with
  fill 0 nor an empty cell with a fill or a payload, and
  `m3World_ReplayJournal` took the same states from a chunk create
  record. Both now refuse such a chunk with `m3_errorFormat`, and
  restore leaves the world as it was. No chunk the library writes is
  refused.
  ([#409](https://github.com/Rawframe-Project/maul3d/pull/409))
- **Restore refuses a wheel direction that is not unit length.** A
  vehicle create takes a wheel direction whose squared length lies
  between 0.81 and 1.21 and stores it normalized, but restore took any
  stored direction in that band, so a restored wheel could push along
  a scaled direction. Restore now requires the squared length within
  1e-5 of 1, about 24 times what normalizing leaves, and refuses
  anything else with `m3_errorFormat`.
  ([#415](https://github.com/Rawframe-Project/maul3d/pull/415))
- **Restore refuses mesh edge flags the mesh would not bake.** A mesh's
  edge flags are derived from its geometry, and contact welding reads
  them, but restore took them as stored. Restore now bakes each mesh's
  flags again and refuses a snapshot whose flags differ, with
  `m3_errorFormat`, or `m3_errorCapacity` when it cannot allocate the
  bake's scratch. No snapshot the library writes is refused. On the
  largest mesh the limits allow, 65522 triangles, a restore took about
  26 to 29 ms with the check against 22 ms without it.
  ([#416](https://github.com/Rawframe-Project/maul3d/pull/416))

## [1.0.5](https://github.com/Rawframe-Project/maul3d/compare/v1.0.4...v1.0.5) (2026-11-05)

### Fixed

- **`M3_NODISCARD` warns under GCC 14 in C23 too.** The macro marks
  every function that returns a status, so that a caller who drops one
  gets a warning. In C it took the attribute only when
  `__STDC_VERSION__` was at least 202311L, but GCC 14 reports 202000L in
  its C23 mode, so under GCC 14 the macro was empty and nothing warned.
  It now takes the attribute in any dialect after C17 whose compiler has
  it. A program built with GCC 14 in C23 that drops a status now gets
  `-Wunused-result`, which fails a build with warnings as errors until
  the call reads the status or says `(void)`. Clang, C17 and C++ builds
  see no change.
  ([#398](https://github.com/Rawframe-Project/maul3d/pull/398))
- **A body in water never steps to a NaN velocity.** Buoyancy sums a
  force and a torque over every shape and water volume, from each
  shape's bounding box. On a long thin body under several dense
  volumes, the torque times the body's inverse inertia could pass float
  range, and a large water drag or body damping then turned the
  infinite spin into a NaN. A debug build trapped in the speed cap, and
  a release build carried the NaN into the world. Now, when a force's or
  torque's velocity increment would leave float range, the step takes it
  again in double precision and holds it within `M3_SPEED_LIMIT` along
  its direction. The hold changes no step whose arithmetic stays finite,
  however large its forces: such a step computes the same bits with it
  as without it. The snapshot and journal formats are unchanged.
  ([#402](https://github.com/Rawframe-Project/maul3d/pull/402))
- **Replay refuses a voxel fill on an empty cell.**
  `m3VoxelChunkShape_SetFill` refuses an empty cell and records nothing,
  but `m3World_ReplayJournal` took such a record and reported success,
  though the record changed nothing. A tape the engine cannot write
  passed as a genuine one. Replay now refuses it with `m3_errorFormat`
  and leaves the world as it was, like any other record the engine never
  writes. Tapes the engine wrote replay as before.
  ([#404](https://github.com/Rawframe-Project/maul3d/pull/404))
- **The library checks every internal yes-or-no answer it computes.**
  Every internal function that returns `bool` now carries
  `M3_NODISCARD`, so a build of the library warns where its own code
  drops such an answer, and the project's checks keep new ones marked.
  No public declaration and no result changes, and a program sees
  nothing new. The marks found the replay bug above, a voxel fill on an
  empty cell.
  ([#405](https://github.com/Rawframe-Project/maul3d/pull/405))

## [1.0.4](https://github.com/Rawframe-Project/maul3d/compare/v1.0.3...v1.0.4) (2026-11-04)

### Fixed

- **A static body takes no velocity.** A static body never moves, but
  `m3CreateBody` used to store a static def's velocities, and
  `m3Body_SetLinearVelocity` and `m3Body_SetAngularVelocity` took a
  static body. The body stayed where it was, but contacts read its
  velocity and carried whatever touched it. Create now refuses a static
  def whose velocity or spin is not zero (a negative zero counts as
  zero) with `m3_errorInvalid`. The two setters refuse a static body,
  whatever the value, and count one misuse. A journal replay refuses
  the same calls, so a 1.0.x tape that gives a static body a velocity no
  longer replays, and `m3World_Restore` refuses a 1.0.x snapshot in
  which a static body moves, with `m3_errorFormat`. Results change only
  for a host that gave a static body a velocity or called a velocity
  setter on one. A shape's `surfaceVelocity` is the way to make a
  conveyor.
  ([#393](https://github.com/Rawframe-Project/maul3d/pull/393))
- **A force never waits for a later step.** A force or torque acts over
  the next step and then clears, but a body that stopped moving before
  that step used to keep it, and the force acted in full whenever the
  body moved again. Such a body was turned static, put to sleep, or
  disabled, and a force applied to a disabled body waited the same
  way. Now `m3Body_ApplyForce`, `m3Body_ApplyTorque` and
  `m3Body_ApplyForceAtPoint` refuse a disabled body as misuse, and so
  does their replay. A body that stops moving drops the force and
  torque it held, so it moves on from rest. `m3World_Restore` refuses,
  with `m3_errorFormat`, a snapshot that holds a force or torque on a
  body that is not an awake, enabled dynamic body. Besides a stuck
  force, that refuses a 1.0.3 snapshot taken after a body with a
  pending force turned kinematic and before the next step, which
  cleared it. Impulses are unchanged. The step is not changed: a 1.0.3
  snapshot that holds neither state nor a moving static body steps to
  the same bits, so 1.0.4 restores it.
  ([#396](https://github.com/Rawframe-Project/maul3d/pull/396))

## [1.0.3](https://github.com/Rawframe-Project/maul3d/compare/v1.0.2...v1.0.3) (2026-11-04)

### Fixed

- **Restore refuses a sleeping dynamic body that moves.** The engine
  never writes a dynamic body that is asleep with a linear or angular
  velocity other than +0.0, but `m3World_Restore` used to accept one
  in a forged or damaged snapshot. The restored body then reported its
  velocity while asleep and resumed it when woken, where a body put to
  sleep through the API starts from rest. Restore now refuses such a
  snapshot with `m3_errorFormat` and leaves the world as it was,
  comparing each component bit for bit, so a -0.0 is refused too.
  Every snapshot the engine writes restores as before, and the check
  leaves stepping as it was.
  ([#380](https://github.com/Rawframe-Project/maul3d/pull/380))
- **Restore refuses a static or kinematic body that sleeps.** Only a
  dynamic body falls asleep: create and every type change wake a body,
  and `m3Body_SetAwake` refuses any other type. `m3World_Restore` used
  to accept a forged or damaged snapshot with a sleeping static or
  kinematic body. It now refuses one with `m3_errorFormat` and leaves
  the world as it was. Every snapshot the engine writes restores as
  before, and the check leaves stepping as it was. A 1.0.2 snapshot
  steps to the same bits, so 1.0.3 restores it.
  ([#392](https://github.com/Rawframe-Project/maul3d/pull/392))

## [1.0.2](https://github.com/Rawframe-Project/maul3d/compare/v1.0.1...v1.0.2) (2026-11-03)

### Fixed

- **A replay leaves no veto for the next live step.** A journal tape
  cut right after a step's veto record, and before that step, still
  replays, since a tape cut at a record boundary is a whole tape. But
  it used to leave those vetoes pending: the host's next live step
  applied them in place of its own pre-solve callback, journaled none
  of them, and two worlds that hashed equal stepped to different bits.
  A replay now drops them when it ends, so the next live step calls the
  callback. Results change only after replaying a tape that ends right
  after a veto record, from the first live step on. A whole session
  replays as before, and a 1.0.1 snapshot steps to the same bits, so
  1.0.2 restores it.
  ([#368](https://github.com/Rawframe-Project/maul3d/pull/368))

## [1.0.1](https://github.com/Rawframe-Project/maul3d/compare/v1.0.0...v1.0.1) (2026-11-03)

### Fixed

- **A journal replay never asks the pre-solve callback.** A replayed
  step that recorded no veto used to call a callback installed on the
  replaying world. A callback that vetoed then made the replay land on
  other bits while it still returned `m3_success`. The replay now
  applies exactly the vetoes each step recorded, as
  `m3World_SetPreSolveCallback` promised; the `m3PreSolveFunction`
  comment, which said to register the callback before replaying, was
  the wrong one and is corrected. Results change only for a replay run
  with a callback installed, which now lands on the recorded bits. A
  1.0.0 snapshot steps to the same bits, so 1.0.1 restores it.
  ([#363](https://github.com/Rawframe-Project/maul3d/pull/363))

## [1.0.0](https://github.com/Rawframe-Project/maul3d/compare/v0.13.1...v1.0.0) (2026-11-03)

### Changed

- **The API is settled, and every 1.x release keeps it.** A program
  that builds against 1.0.0 builds against any later 1.x and means the
  same: a minor release adds functions, types, enum values and fields
  at the end of a struct, and never removes or renames one; a patch
  release only fixes. A change that gives existing inputs a different
  result ships as a `feat` in a minor release, or as a `fix` in a patch
  release when it corrects a result the documentation already
  promised, and its changelog entry says what changes. There is no
  2.0.0. The API and the results are those of 0.13.1.
  ([#355](https://github.com/Rawframe-Project/maul3d/pull/355))
- **The binary interface holds within a minor version.**
  `M3_ABI_VERSION` is now the major and minor version, so a program
  built against 1.0.x headers runs on any 1.0.x library, and
  `m3CreateWorld` refuses a def from another minor version's headers
  with `m3_errorVersion`. The shared library's `SOVERSION` is `1.0`,
  and `find_package(maul3d 1.0)` accepts any later 1.x.
  ([#355](https://github.com/Rawframe-Project/maul3d/pull/355))
- **The C# binding keeps the same promise as the C headers.**
  `bindings/csharp/Maul3D.cs` ships with every release; a name it binds
  is never removed or renamed in 1.x. Bind more of the API in a file of
  your own, so a later `Maul3D.cs` replaces this one. The Godot starter
  kit stays outside the promise.
  ([#355](https://github.com/Rawframe-Project/maul3d/pull/355))
- **Formats.** The snapshot keeps format 6, the journal tape format 7
  and the replay container format 4. They carry the new
  `M3_ABI_VERSION`, so 1.0.0 refuses a snapshot, tape or container
  that 0.13.1 or any earlier release wrote with `m3_errorVersion`.
  From 1.0.0 the patch releases of a minor version read each other's,
  except that a release that changed a result refuses a snapshot
  written before it.

## [0.13.1](https://github.com/Rawframe-Project/maul3d/compare/v0.13.0...v0.13.1) (2026-11-03)

### Changed

- **Formats.** The snapshot keeps format 6, the journal tape format 7
  and the replay container format 4. As in every release, a snapshot,
  tape or container written by another release is refused with
  `m3_errorVersion`.

### Fixed

- **Restore refuses a touching contact pair on a dead shape.** A
  shape's destroy clears the contacts of its pairs, but their keys stay
  until the next step, so a snapshot taken in between holds pairs that
  name a dead shape. Restore checked only that a touching pair was not
  two sensors, so a snapshot could also hold a touching pair on a dead
  shape. After such a restore, `m3Body_GetContactData` and
  `m3Shape_GetContactData` read 24 bytes before the world's transforms
  array, and `m3World_Draw` and `m3Shape_SetFilter` read the same
  missing body. Restore now refuses such bytes with `m3_errorFormat`
  and leaves the world as it was. Snapshots the library writes still
  restore. ([#350](https://github.com/Rawframe-Project/maul3d/pull/350))
- **The contact draw skips a pair that does not touch.**
  `m3World_Draw` with `drawContacts` read the body of each pair's first
  shape before checking whether the pair touched. Drawing between a
  shape's destroy and the next step therefore read in front of the
  transforms array for each pair whose first shape was the dead one.
  Nothing was drawn from those bytes. The draw now skips a pair with no contact points first
  and draws the same primitives as before.
  ([#350](https://github.com/Rawframe-Project/maul3d/pull/350))

## [0.13.0](https://github.com/Rawframe-Project/maul3d/compare/v0.12.0...v0.13.0) (2026-11-02)

### Changed

- **Breaking: five names after the final shape review.** Each keeps
  its value, type and meaning; rename your uses as below. Neither
  binding exposes any of them.

  | 0.12.0 | 0.13.0 |
  |---|---|
  | `m3_voxelShape` | `m3_voxelChunkShape` |
  | `m3Vehicle_GetCompression` | `m3Vehicle_GetWheelCompression` |
  | `m3SoftBody_AnchorToSoft` | `m3SoftBody_AnchorToSoftBody` |
  | `m3DrivetrainDef.autoShift` | `enableAutoShift` |
  | `m3DrivetrainDef.diffMode`, `diffCouple` | `differentialMode`, `differentialCoupling` |
  | `M3_MAX_DRIVETRAIN_CURVE` | `M3_MAX_DRIVETRAIN_CURVE_POINTS` |
  | `M3_SERVO_REACH_LIMIT` | `M3_TARGET_REACH_LIMIT` |
  | `M3_BLAST_LIMIT` | `M3_EXPLOSION_IMPULSE_LIMIT` |

  ([#344](https://github.com/Rawframe-Project/maul3d/pull/344))
- **Breaking: a dropped explosion carve has its own counter.**
  `m3Counters.voxelEditsRefused` counted both voxel edits refused with
  `m3_errorLimit` and explosion carves `m3World_Explode` skipped for
  the same surface bound, which no status reports. It now counts the
  edits only, and the new `m3Counters.voxelCarvesDropped` counts the
  skipped carves. A program that watched `voxelEditsRefused` for
  carves reads `voxelCarvesDropped`.
  ([#346](https://github.com/Rawframe-Project/maul3d/pull/346))
- **Breaking: `m3Counters` drops three fields other calls report.**
  `scratchPeak` and `scratchCapacity` are gone: read them from
  `m3World_GetMemoryUsage`. `snapshotBytes` is gone: call
  `m3World_GetSnapshotSize`. `m3World_GetCounters` no longer measures
  the snapshot.
  ([#347](https://github.com/Rawframe-Project/maul3d/pull/347))
- **Formats.** The snapshot keeps format 6, the journal tape format 7
  and the replay container format 4. As in every release, a snapshot,
  tape or container written by another release is refused with
  `m3_errorVersion`.

### Fixed

- **Breaking: a spherical def refuses a negative cone angle.**
  `m3CreateSphericalJoint` took a negative `coneAngle` while
  `enableCone` was false, a value `m3SphericalJoint_SetConeAngle`
  refuses with the cone on or off. The create now refuses it with
  `m3_errorInvalid` and one misuse whether the cone is on or off, and
  restore and replay refuse such bytes. Pass an angle of zero or more.
  ([#341](https://github.com/Rawframe-Project/maul3d/pull/341))

## [0.12.0](https://github.com/Rawframe-Project/maul3d/compare/v0.11.0...v0.12.0) (2026-11-02)

### Changed

- **Breaking: a def, a default and a create per joint type.**
  `m3JointDef`, `m3DefaultJointDef` and `m3CreateJoint` are gone. Each
  of the twelve types has its own def, default and create:
  `m3SphericalJointDef` with `m3DefaultSphericalJointDef` and
  `m3CreateSphericalJoint`, and the same for the revolute, prismatic,
  weld, distance, generic, wheel, filter, parallel, motor, gear and
  pulley joints. Each def holds only the fields its type reads, so a
  cone on a wheel or a spring on a weld can no longer be written.
  Rename the fields you set as below. A create refuses another type's
  def with `m3_errorInvalid` and one misuse. The default wheel def
  builds: its suspension points down -y with its axle along z. The C#
  `JointDef`, `DefaultJointDef` and `CreateJoint` are replaced by the
  same twelve structs, defaults and creates.

  | 0.11.0 `m3JointDef` field | 0.12.0 |
  |---|---|
  | `type` | gone: call the create for your type |
  | `lowerLimit`, `upperLimit` | spherical `lowerTwist`, `upperTwist`; revolute `lowerAngle`, `upperAngle`; prismatic and wheel `lowerTranslation`, `upperTranslation` |
  | wheel `localAxisB` | `localSpinAxisB` |
  | `genericLinear`, `genericAngular` | `linearModes`, `angularModes` |
  | `genericLinearLower`, `genericLinearUpper` | `linearLower`, `linearUpper` |
  | `genericAngularLower`, `genericAngularUpper` | `angularLower`, `angularUpper` |
  | `genericMotorAxis` | `motorAxis`, `M3_GENERIC_NO_MOTOR` for none |

  ([#299](https://github.com/Rawframe-Project/maul3d/pull/299))
- **Breaking: a dynamic body bounds its contact lever ratio.** A
  colliding shape far from its body's center of mass, on a body a
  joint also holds, let the contact go: past a ratio of about 1e7,
  mass times the squared arm over the moment that arm turns, the
  contact and the joint stopped settling and the body fell through.
  `M3_CONTACT_LEVER_LIMIT`, 1e6, is the new bound. A shape create,
  destroy, resize or density change, a filter change that lets a
  shape collide, and a type change to dynamic are refused with
  `m3_errorLimit` when they would carry the ratio past it. They change
  nothing and count no misuse. Restore and replay refuse such bytes.
  `m3Shape_SetFilter` now returns `m3Result`, so check its status.
  ([#302](https://github.com/Rawframe-Project/maul3d/pull/302))
- **Breaking: body names are UTF-8 with a byte count.**
  `m3Body_SetName(world, body, name, byteCount)` returns `m3Result`.
  It refuses a name longer than `M3_MAX_BODY_NAME_BYTES`, 31 bytes,
  with `m3_errorLimit` where it cut the name, and bytes that are not
  well-formed UTF-8 or hold a zero byte with `m3_errorInvalid`. Each
  refusal keeps the old name and counts one misuse. A count of 0
  clears the name. `m3Body_GetName(world, body, nameOut, capacity)`
  copies the name into your buffer with no terminator and returns its
  byte length; call it with a NULL buffer and capacity 0 to measure.
  ([#293](https://github.com/Rawframe-Project/maul3d/pull/293))
- **Breaking: `m3World_Compare` returns a status.** It takes
  `rowsOut`, `capacity` and `totalOut` in place of `out` and
  `outCount`, writes up to `capacity` rows and sets `*totalOut` to the
  number of differing slots, which may exceed the capacity. Read
  `min(total, capacity)` rows. Worlds of different capacities now
  compare slot by slot instead of being refused. A refusal returns
  `m3_errorInvalid` and counts one misuse, where it returned -1 and
  counted none. `m3EncodeReplay`'s buffer parameter is named
  `containerOut`.
  ([#294](https://github.com/Rawframe-Project/maul3d/pull/294))
- **Breaking: the point test takes a filter, the capsule overlap a
  center.** `m3World_TestPoint(world, point, filter)` answers with the
  lowest shape the filter sees; pass `m3DefaultQueryFilter()` to keep
  the old answer. `m3World_OverlapCapsule` takes a center and two
  points relative to it, as `m3World_CastCapsuleClosest` does, in
  place of two world points.
  ([#297](https://github.com/Rawframe-Project/maul3d/pull/297))
- **Breaking: seven internal math helpers leave `core_math.h`.**
  `m3MinF`, `m3MaxF`, `m3ClampF`, `m3AbsF`, `m3MakeZeroMat3`,
  `m3UnwindAngle` and `m3IntegrateRotation` are no longer declared.
  Use your own. The vector, matrix and quaternion math, `m3ComputeCosSin`
  and `m3Atan2` stay.
  ([#298](https://github.com/Rawframe-Project/maul3d/pull/298))
- **Formats.** The snapshot keeps format 6, the journal tape format 7
  and the replay container format 4. As in every release, a snapshot,
  tape or container written by another release is refused with
  `m3_errorVersion`.

### Fixed

- **A generic joint's motor follows its switch.** It drove the named
  motor axis whether the motor was on or off, so
  `m3Joint_EnableMotor(world, joint, false)` did not stop it. It now
  drives only while the switch is on, like every other motor; set
  `enableMotor` in the def to keep it driving.
  ([#301](https://github.com/Rawframe-Project/maul3d/pull/301))
- **A plane sits in its body's frame everywhere.** The contacts, the
  fast-body sweep, the mover and the shape casts read a plane as world
  space, while the ray casts, overlaps and point test placed it with
  its body. A plane on a moved or turned static body collided in a
  different place than queries found it. A plane on a body at the
  origin collides exactly as before.
  ([#312](https://github.com/Rawframe-Project/maul3d/pull/312))
- **A fast body is swept only against shapes it can touch.** The
  continuous phase moved a fast body back to the time it hit a shape
  it never gets a contact with, so it lost most of a step's travel and
  went through on the next one. It hit planes that are sensors, hidden
  by its filter or on a disabled body, static surfaces its filter
  hides, and shapes of a body it is jointed to with connected
  collision off. The sweep now asks the same pair rule as contacts.
  Scenes with such joints step to different results.
  ([#310](https://github.com/Rawframe-Project/maul3d/pull/310),
  [#315](https://github.com/Rawframe-Project/maul3d/pull/315))
- **The fast-body sweep places offset shapes.** It swept every shape
  as if it sat at its body's origin with no turn, so a fast body could
  pass through an offset box, voxel chunk or plane, or stop in the air
  above one. Bodies with offset shapes step to different results.
  ([#319](https://github.com/Rawframe-Project/maul3d/pull/319))
- **Queries skip what they should.** `m3World_TestPoint` no longer
  reports shapes of disabled bodies, and `m3World_OverlapAabb` and
  `m3World_OverlapSphere` no longer report planes the filter hides or
  planes on disabled bodies.
  ([#296](https://github.com/Rawframe-Project/maul3d/pull/296),
  [#309](https://github.com/Rawframe-Project/maul3d/pull/309))
- **A box overlap refuses a rotation that is not unit length.**
  `m3World_OverlapBox` took any finite quaternion and answered for a
  stretched or shrunk box. A rotation whose squared length is not
  between 0.98 and 1.02 is now refused as the box cast refuses it: the
  call returns 0, zeroes the array and counts one misuse.
  ([#306](https://github.com/Rawframe-Project/maul3d/pull/306))
- **An explosion carves only chunks its filter sees.**
  `m3World_Explode` carved every voxel chunk in reach, including
  chunks its filter hides and chunks on disabled bodies, while its
  push already skipped both.
  ([#318](https://github.com/Rawframe-Project/maul3d/pull/318))

## [0.11.0](https://github.com/Rawframe-Project/maul3d/compare/v0.10.0...v0.11.0) (2026-11-01)

### Added

- **The spherical joint's cone at run time.**
  `m3SphericalJoint_EnableCone`, `IsConeEnabled`, `SetConeAngle` and
  `GetConeAngle` switch and move the swing cone without recreating the
  joint, so a ragdoll keeps its warm impulses. Each call wakes the
  joint's bodies. The angle must be finite and not negative, and
  `EnableCone` refuses to switch the cone on over a negative angle a
  def left. Any other joint type or a stale id is refused with one
  misuse, and the getters then read false and 0.
  ([#205](https://github.com/Rawframe-Project/maul3d/pull/205))

### Changed

- **Breaking: names follow maul2d's and the API's own patterns.**
  Rename your calls as below. Each does what the old name did, except
  where the two height field creates trade names: a call written for
  the old `m3CreateHeightFieldShape` still compiles and now builds the
  native grid, so a program that wants the triangle mesh must call
  `m3CreateHeightFieldMeshShape`.

  | 0.10.0 | 0.11.0 |
  |---|---|
  | `m3AabbResult` in `body.h` | `m3WorldAabb` in `world.h` |
  | `m3Joint_GetConstraintForce`, `GetConstraintTorque` | `m3Joint_GetReactionForce`, `GetReactionTorque` |
  | `m3Joint_SetBreakThresholds` | `m3Joint_SetBreakLimits` |
  | `m3_fixedJoint`, value 3 | `m3_weldJoint`, value 3 |
  | `m3CreateHeightFieldGridShape` | `m3CreateHeightFieldShape` |
  | `m3CreateHeightFieldShape`, the triangle mesh | `m3CreateHeightFieldMeshShape` |
  | `m3CreateSoftBodyTet` | `m3CreateTetSoftBody` |
  | `M3_MOVER_PLANES` | `M3_MAX_MOVER_PLANES` |
  | `m3World_OverlapHullPoints` | `m3World_OverlapHull` |
  | `m3FragmentEvent`'s `comChunk`, `comWorld`, `boundsLo`, `boundsHi` | `localCenter`, `worldCenter`, `lowerBound`, `upperBound` |
  | `m3WaterVolumeDef`'s `lo`, `hi` | `bounds.lowerBound`, `bounds.upperBound` |
  | `m3WheelDef`'s `hertz`, `zeta` | `springHertz`, `springDampingRatio` |
  | `m3Counters`' `misuse`, `allocCalls`, `freeCalls`, `heldPushRetakes` | `misuseCount`, `allocCount`, `freeCount`, `heldPushRetakeCount` |
  | `m3Body_GetRotationalInertia` | `m3Body_GetCentralInertia` |
  | C# `JointType.Fixed` | `JointType.Weld` |
  | Godot `substeps` property | `substep_count` |

  `m3Joint_GetBreakLimits` is new and reads back what
  `m3Joint_SetBreakLimits` set, 0 for a cap that is off.
  ([#207](https://github.com/Rawframe-Project/maul3d/pull/207),
  [#255](https://github.com/Rawframe-Project/maul3d/pull/255),
  [#256](https://github.com/Rawframe-Project/maul3d/pull/256),
  [#257](https://github.com/Rawframe-Project/maul3d/pull/257),
  [#258](https://github.com/Rawframe-Project/maul3d/pull/258),
  [#263](https://github.com/Rawframe-Project/maul3d/pull/263))
- **Breaking: the distance joint has its own range, spring and rest
  length.** Its range is `m3JointDef.minLength` and `maxLength`, set
  with `m3DistanceJoint_SetLengthRange` and read with
  `GetLengthRange`. Its spring is switched by the def's `enableSpring`
  with `springHertz` and `springDampingRatio`, and by
  `m3Joint_EnableSpring` and the spring setters at run time. It pulls
  toward `m3JointDef.length`, set with `m3DistanceJoint_SetLength`,
  which need not lie inside the range. The joint takes no limit and no
  motor, so a def that still sets the range through `enableLimit` or
  the spring through `enableMotor` is refused at create, as are the
  limit and motor calls on it. The def's spring fields now switch the
  spring at create on every joint type that takes one. The C#
  `JointDef` gains `MinLength`, `MaxLength`, `Length`, `EnableSpring`,
  `SpringHertz` and `SpringDampingRatio`.
  ([#191](https://github.com/Rawframe-Project/maul3d/pull/191),
  [#202](https://github.com/Rawframe-Project/maul3d/pull/202))
- **Breaking: kinds and modes are fixed-width integers.**
  `m3BodyType`, `m3ShapeType`, `m3JointType` and `m3AxisMode` are
  `int32_t` typedefs with the same named values, so source that uses
  the names compiles as before. `m3DrivetrainDef.diffMode` is an
  `m3DifferentialMode`: `m3_differentialOpen`,
  `m3_differentialLimitedSlip` or `m3_differentialLocked`. The generic
  joint's modes are `m3AxisMode` arrays, so `m3JointDef` grows from
  248 to 272 bytes. The C# defs hold `BodyType`, `JointType` and a new
  `AxisMode` enum.
  ([#282](https://github.com/Rawframe-Project/maul3d/pull/282))
- **Breaking: refusals a correct program can meet return a status.**
  These calls carry `M3_NODISCARD` and return `m3Result`:
  - `m3VoxelChunkShape_SetVoxel`, `ClearVoxel`, `SetFill` and
    `ClearBox` return `m3_errorLimit` when the chunk's surface would
    pass `M3_MAX_VOXEL_SURFACE_BOXES`, 2048 boxes, and change nothing.
    `ClearBox` writes its count through a new `int32_t* clearedOut`.
  - `m3SoftBody_PinParticle`, `AnchorParticle` and `AnchorToSoft`
    return `m3_errorLimit` for a full table of
    `M3_MAX_SOFTBODY_ANCHORS`.
  - `m3Body_SetType`, `m3Body_SetTargetTransform`,
    `m3Shape_SetDensity`, `m3Shape_SetSphere` and `m3Shape_SetCapsule`
    return `m3_errorLimit` for a body mass past `M3_MASS_LIMIT`, a
    joint past its lever ratio, a type change the body's shapes, joints
    or speed refuse, or a servo target out of reach.

  A refusal the world's state decides no longer counts misuse, in
  these calls and in the shape and joint creates and `m3DestroyShape`.
  A stale id is `m3_errorStale`, a density past `M3_DENSITY_LIMIT`
  `m3_errorLimit` and a bad argument `m3_errorInvalid`, each still
  counting one misuse.
  ([#265](https://github.com/Rawframe-Project/maul3d/pull/265),
  [#266](https://github.com/Rawframe-Project/maul3d/pull/266),
  [#268](https://github.com/Rawframe-Project/maul3d/pull/268))
- **Breaking: `m3World_Step` returns `m3_errorLimit` past its
  published bounds.** A dt below `M3_MIN_STEP` or above
  `M3_STEP_LIMIT`, an infinite one included, and more than
  `M3_MAX_SUBSTEPS` substeps were `m3_errorInvalid`. A NaN dt, a dt of
  zero or below and fewer than one substep stay `m3_errorInvalid`.
  Each still counts one misuse. The step's second parameter is named
  `substepCount`.
  ([#283](https://github.com/Rawframe-Project/maul3d/pull/283),
  [#263](https://github.com/Rawframe-Project/maul3d/pull/263))
- **Breaking: list calls take the filter before the array and return
  the true total.** `m3World_OverlapAabb`, `OverlapSphere`,
  `OverlapCapsule`, `OverlapBox`, `OverlapHull` and `CastRayAll` take
  the query filter before the output array. `m3World_OverlapAabb`
  takes one `m3WorldAabb` in place of its two corners. Those six,
  `m3World_CollideMover`, `m3Body_GetContactData` and
  `m3Shape_GetContactData` write at most capacity entries and return
  the total, which may exceed the capacity, where they returned the
  count written. A NULL array with capacity 0 measures. A NULL array
  with a positive capacity, or a negative capacity, is refused with one
  misuse by these calls and by `m3World_GetBodies`, `GetJoints`,
  `m3Body_GetShapes` and `GetJoints`, which took both before.
  ([#207](https://github.com/Rawframe-Project/maul3d/pull/207),
  [#216](https://github.com/Rawframe-Project/maul3d/pull/216))
- **Breaking: a refused list call or snapshot zeroes the caller's
  buffer.** Every list call above and `m3World_Compare` zero their
  array over its whole capacity when they refuse, a stale id included,
  so an earlier answer is never read as this one. A successful answer,
  an empty one included, writes only its entries. A refused
  `m3World_Snapshot` zeroes its buffer over its capacity, so a host
  that rings snapshot buffers should size each with
  `m3World_GetSnapshotSize` first.
  ([#259](https://github.com/Rawframe-Project/maul3d/pull/259))
- **Breaking: one hit type for every cast.** `m3CastHit`
  {`shapeId`, `point`, `normal`, `fraction`} replaces
  `m3RayCastResult` and `m3RayHit`. `m3World_CastRayClosest`,
  `CastSphereClosest`, `CastCapsuleClosest`, `CastBoxClosest`,
  `CastHullClosest` and `CastMover` return `bool` and take
  `m3CastHit* hitOut` last. Each clears it first, so a miss leaves
  zeros, and a NULL `hitOut` returns false with one misuse.
  `m3World_CastRayAll` fills `m3CastHit`. The C# `RayCastResult` is
  `CastHit`, and `CastRayClosest` takes `out CastHit hit`.
  ([#211](https://github.com/Rawframe-Project/maul3d/pull/211))
- **Breaking: sensor events name the sensor, the visitor and the
  step.** `m3SensorEvents` holds arrays of `m3SensorBeginEvent` and
  `m3SensorEndEvent`, each {`sensorShapeId`, `visitorShapeId`,
  `step`}, in place of the contact event structs with `shapeIdA` and
  `shapeIdB`. `step` is the world's step count before the step, so the
  first step's events carry 0.
  ([#217](https://github.com/Rawframe-Project/maul3d/pull/217))
- **Breaking: snapshot, journal and replay sizes are 64-bit, with no
  cap.** `m3World_GetSnapshotSize`, `m3World_Snapshot`,
  `m3World_Restore`, `m3World_StartJournal`, `m3World_StopJournal`,
  `m3World_ReplayJournal`, `m3DescribeJournal`,
  `m3GetEncodedReplaySize`, `m3EncodeReplay` and `m3DecodeReplay` take
  and return `int64_t` sizes, as do `m3ReplayView`'s sizes,
  `m3JournalInfo`'s counts and `m3Counters.snapshotBytes`, and the C#
  snapshot calls take `long`. `M3_MAX_SNAPSHOT_BYTES` is removed, and
  `m3CreateWorld` no longer limits mesh and hull slots, and a height
  field grid's create no longer refuses samples, to keep a snapshot
  under 2 GiB. On a 32-bit target a size past
  `SIZE_MAX` is `m3_errorInvalid`.
  ([#226](https://github.com/Rawframe-Project/maul3d/pull/226))
- **Breaking: what a failed call leaves in `bytesOut`.**
  `m3World_Snapshot` and `m3World_StopJournal` write 0 when the world
  is NULL, where they left it. A stop refused as busy, from the world's
  own callback, leaves it as it was, where it wrote 0.
  `m3EncodeReplay` leaves it as it was on any failure, where it
  wrote 0.
  ([#210](https://github.com/Rawframe-Project/maul3d/pull/210),
  [#215](https://github.com/Rawframe-Project/maul3d/pull/215))
- **Breaking: `m3IsCpuBackendSupported` returns `bool`** in place of
  an `int32_t` 1 or 0, and `m3Hash64` takes an `int64_t` byte count.
  ([#260](https://github.com/Rawframe-Project/maul3d/pull/260))
- **Breaking: joints solve their coupled rows as one block.** A
  slider, weld or generic weld whose anchor sits far from its body's
  center of mass gave way by metres: on a 100 m arm a slider sagged
  2.4 m off its axis in a second. It now holds within 1e-4 m. The
  prismatic, weld, revolute, wheel and generic joints step to
  different results, and the joint-heavy bench scene costs about 18%
  more a step, the others about 5%.
  ([#232](https://github.com/Rawframe-Project/maul3d/pull/232))
- **Breaking: `m3Counters.awakeCount` counts only enabled bodies.** A
  body disabled while awake keeps its awake flag and was counted,
  though it takes no part in the step.
  ([#287](https://github.com/Rawframe-Project/maul3d/pull/287))
- **Formats.** Journal tapes are format 7 and the replay container is
  format 4, with a 56-byte header. As in every release, a snapshot,
  tape or container written by another release is refused with
  `m3_errorVersion`.
  ([#191](https://github.com/Rawframe-Project/maul3d/pull/191),
  [#202](https://github.com/Rawframe-Project/maul3d/pull/202),
  [#205](https://github.com/Rawframe-Project/maul3d/pull/205),
  [#226](https://github.com/Rawframe-Project/maul3d/pull/226),
  [#282](https://github.com/Rawframe-Project/maul3d/pull/282))

### Removed

- **Breaking: the `m3real` typedef.** Every call and field that used
  it takes `float`, the same type, so replace the name and nothing else
  moves.
  ([#262](https://github.com/Rawframe-Project/maul3d/pull/262))

### Fixed

- A shape created in a destroyed shape's slot took over its contact
  pairs: an end event for a touch it never had, a lost begin event, the
  dead pair's warm impulses, and for a sleeping pair a world that no
  longer stepped like one restored at the same moment. A destroy now
  forgets its shape's pairs. The first destroy after a step builds an
  index of the pairs, about 0.4 ms in a world of 138,000 pairs, and
  later destroys cost what they did.
  ([#219](https://github.com/Rawframe-Project/maul3d/pull/219),
  [#223](https://github.com/Rawframe-Project/maul3d/pull/223))
- A free hook that read a shape or body back during its destroy found
  a live id over content already freed. The id is now stale before any
  content is freed.
  ([#278](https://github.com/Rawframe-Project/maul3d/pull/278))
- A reader called from the free hook during `m3DestroyWorld` walked
  pools already freed, a use after free under AddressSanitizer. The
  hook now finds an empty world, and every writer it calls is refused
  as busy.
  ([#285](https://github.com/Rawframe-Project/maul3d/pull/285))
- `m3EncodeReplay` copied into an output that overlapped the snapshot
  or the tape, which C leaves undefined. It now refuses with
  `m3_errorInvalid` and writes nothing.
  ([#281](https://github.com/Rawframe-Project/maul3d/pull/281))
- A call given a NULL world and a live id returned `m3_errorStale`. It
  returns `m3_errorInvalid`.
  ([#275](https://github.com/Rawframe-Project/maul3d/pull/275))
- `m3World_StopJournal` on an overflowed journal returned
  `m3_errorState` with one misuse, where its documentation says
  `m3_errorCapacity`. It returns `m3_errorCapacity` and counts none.
  ([#221](https://github.com/Rawframe-Project/maul3d/pull/221))
- The joint create accepted `enableCone` on every type. On a wheel it
  switched steering on at 0 Hz, and the world's own snapshot was then
  refused by its restore. Only the spherical joint takes it now.
  ([#204](https://github.com/Rawframe-Project/maul3d/pull/204))
- `m3World_Restore` accepted values no call can write, and now refuses
  them with `m3_errorFormat`: a motor joint aim past 4e15 m on any
  axis, a nonzero third drive value on a joint type that never writes
  it, and a touching pair of two sensors, which the next step reported
  as a sensor event.
  ([#198](https://github.com/Rawframe-Project/maul3d/pull/198),
  [#201](https://github.com/Rawframe-Project/maul3d/pull/201),
  [#225](https://github.com/Rawframe-Project/maul3d/pull/225))
- `m3World_Restore` took the body name slots without a check, so a
  snapshot whose name slot held no zero byte restored, and
  `m3Body_GetName` then returned text that ran past its slot. Restore
  refuses such a slot with `m3_errorFormat`.
  ([#292](https://github.com/Rawframe-Project/maul3d/pull/292))
- `m3replay` sized a container with a 32-bit offset on Windows and
  32-bit Linux, so a container past 2 GiB read as invalid. It uses a
  64-bit offset and names each read failure.
  ([#231](https://github.com/Rawframe-Project/maul3d/pull/231))

## [0.10.0](https://github.com/Rawframe-Project/maul3d/compare/v0.9.0...v0.10.0) (2026-10-29)

### Added

- **Readers for wheel steering.** `m3WheelJoint_IsSteeringEnabled`,
  `m3WheelJoint_GetTargetSteeringAngle`, `GetSteeringHertz`,
  `GetSteeringDampingRatio` and `GetMaxSteeringTorque` read back what
  the steering setters store.
  ([#188](https://github.com/Rawframe-Project/maul3d/pull/188))

### Changed

- **Breaking: public names follow the Maul family's naming rule.** A call
  on one object is named after that object. A call that accepts only one
  joint or shape kind is named after that kind. Getters take `Get`, and
  every on/off switch is an `Enable` / `Is...Enabled` pair. Hook types end
  in `Function`. Rename your calls as below. Each one does what the old
  name did, except `m3Body_Enable`, which now takes a bool, and steering,
  covered in the next item.

  | 0.9.0 | 0.10.0 |
  |---|---|
  | `m3TaskFn`, `m3EnqueueTaskFn`, `m3FinishTaskFn` | `m3TaskFunction`, `m3EnqueueTaskFunction`, `m3FinishTaskFunction` |
  | `m3PreSolveFn` | `m3PreSolveFunction` |
  | `m3ResultName` | `m3GetResultName` |
  | `m3CpuSupportsBackend` | `m3IsCpuBackendSupported` |
  | `m3World_SnapshotSize` | `m3World_GetSnapshotSize` |
  | `m3Body_Enable` and `m3Body_Disable` | `m3Body_Enable` with `true` or `false` |
  | `m3BodyDef.isEnabled` | `m3BodyDef.enable` |
  | `m3Body_SetBullet`, `m3Body_IsBullet` | `m3Body_EnableBullet`, `m3Body_IsBulletEnabled` |
  | `m3BodyDef.isBullet` | `m3BodyDef.enableBullet` |
  | `m3Shape_EnablePreSolve`, `m3Shape_IsPreSolveEnabled` | `m3Shape_EnablePreSolveEvents`, `m3Shape_IsPreSolveEventsEnabled` |
  | `m3Shape_SetMeshMaterials` | `m3MeshShape_SetMaterials` |
  | `m3VoxelChunk_SetVoxel`, `ClearVoxel`, `ClearBox`, `SetFill` | `m3VoxelChunkShape_SetVoxel`, `ClearVoxel`, `ClearBox`, `SetFill` |
  | `m3Joint_SetTargetAngle` | `m3RevoluteJoint_SetTargetAngle` |
  | `m3Joint_SetTargetRotation` | `m3SphericalJoint_SetTargetRotation` |
  | `m3Joint_SetSteer` | see the next item |
  | `m3Joint_GetSteerAngle` | `m3WheelJoint_GetSteeringAngle` |
  | `m3Vehicle_SelectGear` | `m3Vehicle_SetGear` |
  | C# `Native.ResultName` | `Native.GetResultName` |
  | C# `Native.SnapshotSize` | `Native.GetSnapshotSize` |
  | C# `BodyDef.IsBullet` | `BodyDef.EnableBullet` |
  | C# `BodyDef.IsEnabled` | `BodyDef.Enable` |

  Struct layouts and the snapshot format are unchanged. The journal stays
  at format 3. ([#188](https://github.com/Rawframe-Project/maul3d/pull/188))
- **Breaking: wheel steering has a switch and a setter per value.**
  `m3Joint_SetSteer(enable, targetAngle, hertz, zeta, maxEffort)` becomes
  `m3WheelJoint_EnableSteering(enable)` and four setters:
  `m3WheelJoint_SetTargetSteeringAngle`, `SetSteeringHertz`,
  `SetSteeringDampingRatio` and `SetMaxSteeringTorque`. `zeta` is now
  the damping ratio, and the budget is a torque, 0 for no cap. Steering
  keeps its values while it is off. As before, enabled steering needs a
  positive frequency. Because the switch is now a call of its own, set
  the frequency first and then enable steering: enabling it before any
  frequency is set is refused and counts one misuse. Each call records
  its own journal entry. A tape that steers is therefore longer than the
  same scene recorded with 0.9.0, and its bytes hash differently, while
  the simulation itself is unchanged.
  ([#188](https://github.com/Rawframe-Project/maul3d/pull/188))

### Fixed

- The motor joint's getters read zeros for a joint of another type
  without counting a misuse. They now count one, as the wheel joint's
  steering getters do.
  ([#188](https://github.com/Rawframe-Project/maul3d/pull/188))

## [0.9.0](https://github.com/Rawframe-Project/maul3d/compare/v0.8.0...v0.9.0) (2026-10-29)

### Added

- **Getters for joint limits, motors and springs.** `m3Joint_IsLimitEnabled`
  and `m3Joint_GetLimits`, `m3Joint_IsMotorEnabled`,
  `m3Joint_GetMotorSpeed` and `m3Joint_GetMaxMotorEffort`, and
  `m3Joint_IsSpringEnabled`, `m3Joint_GetSpringHertz` and
  `m3Joint_GetSpringDampingRatio` read back what the setters store.
  ([#185](https://github.com/Rawframe-Project/maul3d/pull/185))
- **Getters for the motor joint.** `m3MotorJoint_GetMaxForce`,
  `GetMaxTorque`, `GetLinearOffset` and `GetAngularOffset`.
  ([#187](https://github.com/Rawframe-Project/maul3d/pull/187))

### Changed

- **Breaking: a joint's limits, motor and spring each have a switch and a
  setter per value.** `m3Joint_SetLimits(enable, lower, upper)` becomes
  `m3Joint_EnableLimit(enable)` and `m3Joint_SetLimits(lower, upper)`.
  `m3Joint_SetMotor(enable, speed, maxEffort)` becomes
  `m3Joint_EnableMotor`, `m3Joint_SetMotorSpeed` and
  `m3Joint_SetMaxMotorEffort`.
  `m3Joint_SetSpring(enable, hertz, dampingRatio)` becomes
  `m3Joint_EnableSpring`, `m3Joint_SetSpringHertz` and
  `m3Joint_SetSpringDampingRatio`. A part keeps its values while it is
  off. A limit range must be ordered when it is set and whenever the
  limit is on, and a spring may hold 0 Hz while it is off. Gear, pulley,
  fixed, parallel, filter, generic and motor joints now refuse limits
  instead of ignoring them.
  ([#185](https://github.com/Rawframe-Project/maul3d/pull/185),
  [#187](https://github.com/Rawframe-Project/maul3d/pull/187))
- **Breaking: the motor joint has its own budgets and aim.** Its force
  and torque budgets are `m3JointDef.maxForce` and `maxTorque`, set at
  run time with `m3MotorJoint_SetMaxForce` and `m3MotorJoint_SetMaxTorque`,
  instead of `lowerLimit`, `upperLimit` and `m3Joint_SetLimits`.
  `m3Joint_SetMotorPose(offset, rotation)` becomes
  `m3MotorJoint_SetOffsets(linearOffset, angularOffset)`. `m3JointDef`
  grows from 216 to 224 bytes, and journal tapes use format 3, so tapes
  from earlier releases are refused. The C# `JointDef` gains `MaxForce`
  and `MaxTorque`.
  ([#187](https://github.com/Rawframe-Project/maul3d/pull/187))
- **Breaking: two switches are renamed.** `m3JointDef.collideConnected`
  becomes `enableConnectedCollision`, with
  `m3Joint_EnableConnectedCollision` and
  `m3Joint_IsConnectedCollisionEnabled` in place of
  `m3Joint_SetCollideConnected` and `m3Joint_GetCollideConnected`.
  `m3WorldDef.enableSleeping` becomes `enableSleep`, with
  `m3World_EnableSleep` and `m3World_IsSleepEnabled` in place of
  `m3World_EnableSleeping` and `m3World_IsSleepingEnabled`. The C#
  fields follow. The renames alone leave the def layouts and the
  snapshot unchanged.
  ([#182](https://github.com/Rawframe-Project/maul3d/pull/182))

### Fixed

- `m3Joint_SetMotor` wrote into the motor slot of any joint. On a gear it
  overwrote the bodies' reference spins, so meshed gears at rest turned
  to a new relation, and past a half turn the world's snapshot could no
  longer be restored. On a motor joint it moved the servo's aim. Only
  revolute, prismatic, wheel, generic and distance joints take a motor
  now, and the motor calls refuse every other type.
  ([#184](https://github.com/Rawframe-Project/maul3d/pull/184))

## [0.8.0](https://github.com/Rawframe-Project/maul3d/compare/v0.7.0...v0.8.0) (2026-10-28)

### Added

- **`m3WorldDef.pairCapacity` and the dropped pair count.** The pair
  table's size is now set by the def: 0 takes 8 pairs per shape, the
  old fixed size, and the bound is `M3_MAX_PAIR_CAPACITY`. When a step
  finds more overlapping pairs than the table holds, it keeps the pairs
  of the lowest keys, drops the rest for that step, and counts them in
  `m3Counters.pairsDropped`. A program that sees the count grow should
  raise `pairCapacity`.
  ([#167](https://github.com/Rawframe-Project/maul3d/pull/167))

### Changed

- **Breaking: `m3World_Step` returns `m3Result` and must not be
  discarded.** It returns `m3_errorInvalid` for a null world or a time
  step or substep count out of range, and `m3_errorBusy` from host code
  the world is running. A world now takes its whole step scratch at
  create, sized at its capacities, so a step never asks the allocator
  and can no longer stall for memory. `m3CreateWorld` needs about
  7.2 KiB more per shape slot than before, 14.5 MiB more for the default
  world, and refuses with `m3_errorCapacity` a world whose scratch would
  pass 2 GiB. `m3World_GetMemoryUsage` gives the exact figure. The C#
  binding's `Step` returns `Result`.
  ([#165](https://github.com/Rawframe-Project/maul3d/pull/165))
- **Breaking: a full pair table no longer stalls the step.** It drops
  the pairs of the highest keys for that step, as above, and the step
  returns `m3_success`. The snapshot format moves to 6: its header is
  60 bytes and carries the pair capacity, so snapshots from earlier
  releases are refused with `m3_errorVersion`.
  ([#167](https://github.com/Rawframe-Project/maul3d/pull/167))
- **Breaking: refusals return the family's format, limit and busy
  statuses.** `m3_errorFormat` (-8) is returned for malformed snapshot, journal tape and replay
  container bytes, and counts no misuse. `m3_errorLimit` (-9) is
  returned by a create, `m3CreateWorld`, `m3Character_SetStance` and
  `m3DestroyShape` for an argument past a published bound, and counts
  one misuse; a NaN stays `m3_errorInvalid`. `m3_errorBusy` (-10) is
  returned by every writer refused because a step, a query, a draw or
  a library callback is running on the world, and counts one misuse.
  Every fixed bound a call refuses is now a constant in
  `maul3d/base.h` or in the soft body and vehicle headers. Code that
  compared against `m3_errorState` or `m3_errorInvalid` for these
  cases must compare against the new statuses.
  ([#141](https://github.com/Rawframe-Project/maul3d/pull/141))
- **Breaking: the public counts are renamed.**
  `M3_SOFTBODY_MAX_PARTICLES`, `_EDGES`, `_ANCHORS` and `_TETS` become
  `M3_MAX_SOFTBODY_PARTICLES`, `_EDGES`, `_ANCHORS` and `_TETS`;
  `M3_SOFTBODY_MAX_PRESSURE` becomes `M3_SOFTBODY_PRESSURE_LIMIT`;
  `M3_VEHICLE_MAX_WHEELS` becomes `M3_MAX_VEHICLE_WHEELS`; and
  `M3_DRIVETRAIN_MAX_CURVE` and `_GEARS` become
  `M3_MAX_DRIVETRAIN_CURVE` and `_GEARS`.
  ([#141](https://github.com/Rawframe-Project/maul3d/pull/141))
- **Breaking: `m3JointDef` drops `genericReserved`** and shrinks from
  224 to 216 bytes, and `m3FragmentEvent` drops `pad`. Journal tapes
  use format 2, so tapes from earlier releases are refused.
  ([#139](https://github.com/Rawframe-Project/maul3d/pull/139))
- **Breaking: free bodies turn by a splitting of Euler's equations.**
  The implicit spin step damped tumbling bodies: a 0.5 by 1 by 1.5 m
  box lost up to 14% of its energy in a second at 20 rad/s. A free
  dynamic body now keeps its world angular momentum to rounding and its
  energy within a bounded error, and symmetric tops and spheres turn
  exactly. Every tumbling body's trajectory changes.
  ([#135](https://github.com/Rawframe-Project/maul3d/pull/135),
  [#140](https://github.com/Rawframe-Project/maul3d/pull/140))
- **Breaking: static mesh, height field and voxel geometry is
  bounded.** Mesh vertices and height samples must lie within
  `M3_GEOMETRY_LIMIT`, 1e8 m, of their body, and height field and
  voxel cells within `M3_CELL_LIMIT`, 1e5 m. Create and replay return
  `m3_errorLimit` past either bound, and restore refuses such content
  with `m3_errorFormat`. `M3_MAX_WATER_VOLUMES` moves to
  `maul3d/world.h`.
  ([#152](https://github.com/Rawframe-Project/maul3d/pull/152))
- **Breaking: a capsule's moment about its own axis is the closed
  form.** It was a difference of two large terms in float: a capsule of
  radius 0.5 m with a half length of 5000 m was refused below the
  inertia floor, and a 1000 m one spun about its axis with only float
  noise for a moment. Capsule trajectories change by rounding.
  ([#172](https://github.com/Rawframe-Project/maul3d/pull/172))
- **Breaking: soft particles in water take the drag implicitly.** A
  particle's water drag was an explicit step after its speed cap, so a
  large drag flipped and multiplied its velocity every substep until the
  lattice went NaN. It now takes the rigid body's implicit form and
  never passes the flow; soft bodies in water move slightly differently
  for every drag.
  ([#171](https://github.com/Rawframe-Project/maul3d/pull/171))
- Shape casts and continuous collision over a height field grid, a mesh
  or a voxel chunk try only the pieces within reach of their path, so a
  long diagonal path no longer pays for the whole surface: a cast
  skimming a 255 by 255 grid along its diagonal took 37.6 ms and now
  takes under 2 ms. No result changes.
  ([#153](https://github.com/Rawframe-Project/maul3d/pull/153))
- A BVH gather fills an 8 KiB bitmap instead of 128 KiB stack arrays,
  so the narrow phase keeps under 48 KiB on the stack and a thread that
  runs task ranges needs 64 KiB of stack. Long ray casts over meshes run
  about four times faster. No result changes.
  ([#166](https://github.com/Rawframe-Project/maul3d/pull/166))

### Fixed

- Shape casts, continuous collision and character moves took a height
  field grid for a point at its body's origin: casts over the grid
  missed it, a fast body passed through it and a character walking onto
  it fell through. They now see the grid's triangles, and a mover on a
  mesh, grid or voxel chunk gets the plane of its nearest piece. Casts
  also no longer stop after 64 pieces of a mesh or voxel chunk.
  ([#146](https://github.com/Rawframe-Project/maul3d/pull/146))
- A ray from far away at a sphere or a capsule lost its normal to
  cancellation: from 10 km it got a normal of (0, 1, 0), and from 1e10 m
  a NaN hit. Rays are now solved about their closest approach.
  ([#147](https://github.com/Rawframe-Project/maul3d/pull/147))
- A writer that the host's allocator called from inside a content
  create, a broadphase rebuild, a restore, a replay or a destroy ran
  and changed the world under the call, which read freed or moved
  memory. It now returns `m3_errorBusy`, changes nothing and counts one
  misuse.
  ([#160](https://github.com/Rawframe-Project/maul3d/pull/160))
- A hull create the allocator refused returned `m3_errorInvalid` and
  counted a misuse, as for a degenerate cloud. It now returns
  `m3_errorCapacity` and counts nothing.
  ([#161](https://github.com/Rawframe-Project/maul3d/pull/161))
- With task hooks, height field pairs on different threads shared one
  scratch allocator without synchronization, which raced and could
  crash. Each pair now builds its cell window in a buffer of its own.
  ([#164](https://github.com/Rawframe-Project/maul3d/pull/164))
- `m3Joint_SetTargetTranslation` on a wheel joint zeroed its steering's
  frequency, damping and budget, so the wheel stopped steering and its
  world's snapshot was refused by restore. The steering now keeps its
  values.
  ([#175](https://github.com/Rawframe-Project/maul3d/pull/175))
- A crafted snapshot with a gear spin near 1e30 restored, and the next
  step never returned: the gear's angle wrap stepped 2π at a time.
  Restore now refuses a gear spin outside a half turn, and the wrap runs
  in constant time.
  ([#177](https://github.com/Rawframe-Project/maul3d/pull/177))
- Restore took values no create or setter stores: a body sleep
  threshold of 0, a target rotation other than the identity on a joint
  that keeps it, an enabled limit with lower above upper, a negative
  cone angle or pulley rope constant, and a character slope cosine
  below that of 1.5 rad. It now refuses each with `m3_errorFormat`.
  ([#179](https://github.com/Rawframe-Project/maul3d/pull/179))

## [0.7.0](https://github.com/Rawframe-Project/maul3d/compare/v0.6.0...v0.7.0) (2026-10-27)

### Changed

- **Breaking: a joint whose bodies have a lever ratio past 1e10, the
  guide's joint lever limit, is refused.** The ratio is the sum of
  each body's largest turn, the top eigenvalue of [r]ᵀ I⁻¹ [r] in its
  own frame, over the sum of their inverse masses; static and
  kinematic bodies add nothing. It applies to the spherical, revolute,
  prismatic, fixed, wheel and motor joints, whose blocks undo each
  other well before the 1e15 the guide used to give; the distance,
  generic, parallel, gear, pulley and filter joints keep no such
  limit. Joint create returns `m3_errorInvalid` and counts one misuse,
  and so does a shape create on a jointed body. `m3DestroyShape`,
  `m3Shape_SetSphere`, `m3Shape_SetCapsule`, `m3Shape_SetDensity` and
  `m3Body_SetType` refuse a change that would carry a joint past the
  limit, change nothing and count one misuse. Journal replay and
  restore refuse it with `m3_errorInvalid`. No result changes within
  the limit.
  ([#118](https://github.com/Rawframe-Project/maul3d/pull/118))
- **Breaking: shape geometry is taken only in the form create leaves
  it.** Create, replay, the sphere and capsule setters and restore
  check every shape slot with one rule: a field the shape type does
  not use is zero, and a plane's normal is unit length.
  `m3CreatePlaneShape` refuses an offset past 1e15 m, and
  `m3CreateSoftBody` and `m3CreateSoftBodyTet` refuse a particle past
  1e15 m on any axis. The step now holds every body and soft particle
  within 1e15 m, the position limit every create keeps, rather than at
  1e18 m, and restore bounds positions there.
  ([#123](https://github.com/Rawframe-Project/maul3d/pull/123))
- **Breaking: a world's snapshot is bounded by `M3_MAX_SNAPSHOT_BYTES`
  (`INT32_MAX`) and sized in 64 bits.** `m3CreateWorld` refuses a def
  whose capacities could pass the bound with `m3_errorCapacity` before
  allocating anything; the guide gives the bytes per slot, near
  278,000 shape slots or 1,638 mesh slots with nothing else.
  `m3CreateHeightFieldGridShape` refuses a grid that would carry the
  snapshot past the bound with `m3_errorCapacity`, and replay refuses
  it with `m3_errorInvalid`. Before, the snapshot size was counted in
  32 bits and a world large enough wrapped it. No result changes.
  ([#126](https://github.com/Rawframe-Project/maul3d/pull/126))

### Fixed

- A soft particle whose collision query met more than 32 boxes of a
  voxel chunk or triangles of a mesh wrote past a 32-entry stack
  array. The gather now stops at 32 and keeps the same first 32 hits
  in the same order, so results are unchanged otherwise.
  ([#120](https://github.com/Rawframe-Project/maul3d/pull/120))

## [0.6.0](https://github.com/Rawframe-Project/maul3d/compare/v0.5.0...v0.6.0) (2026-10-27)

### Changed

- **Breaking: only the release that wrote a snapshot, a journal tape
  or a replay container reads it.** All three formats now start with
  the 16-byte state prefix shared with maul2d: a magic, the ABI
  version, the format number and the header size. The snapshot format
  is 5, the journal tape format is 1 (a tape had no header before) and
  the replay container format is 3, with the magic `M3RP` in place of
  `M3J1`. Each magic reads in file order, so a hex dump starts with
  `M3SN`, `M3JN` or `M3RP`. Bytes from another release, or a snapshot
  from another build, are refused with `m3_errorVersion` instead of
  `m3_errorInvalid`, and a container holding another release's
  snapshot or tape is refused the same way. `m3World_StartJournal`
  now needs a buffer of at least 16 bytes, and `m3World_ReplayJournal`
  refuses zero bytes as `m3_errorInvalid` instead of replaying them as
  an empty tape. `m3GetEncodedReplaySize` returns 0 for sizes that
  cannot be a snapshot and a tape, and for a container past
  `INT32_MAX` bytes. A host keeps assets, not state, across an
  upgrade; `docs/internals/state-formats.md` gives the layouts
  ([#109](https://github.com/Rawframe-Project/maul3d/pull/109),
  [#110](https://github.com/Rawframe-Project/maul3d/pull/110)).

### Added

- `m3Counters.heldPushRetakes` counts each push a character, a soft
  particle or a wheel lands that is taken again in double because the
  float result was not finite. Like `voxelEditsRefused`, it is a
  counter, not state: it is not hashed, snapshotted or journaled, and
  a restore leaves it as it is
  ([#111](https://github.com/Rawframe-Project/maul3d/pull/111)).

### Fixed

- The gyroscopic step no longer gains energy. One Newton iteration of
  the implicit step could overshoot near a singular Jacobian: 50
  boxes tumbling with the angular cap raised gained up to 1e5 times
  their rotational energy, and rods and plates gained energy at far
  smaller turns. A large change of spin is now redone in pieces of at
  most half a radian, any remaining gain is scaled away, and a step
  that leaves float range is retaken at unit inertia scale. In the
  issue's scenes no box now ends above its start energy by more than
  1e-6; implicit Euler's own damping is unchanged.
  Golden and bench hashes are unchanged; the whole bench costs about
  1.6% more instructions
  ([#107](https://github.com/Rawframe-Project/maul3d/pull/107)).

### Security

- Restore now bounds the state values that were checked only for
  being finite, each by the range that create, the setters or the step
  give it: soft-body rest lengths, tet rest volumes and closed rest
  volume, a wheel's compression, a character's slope limit and ground
  normal, joint targets by joint type and the ranges of limited
  generic axes, a body's sleep time and the gust phase. A value outside its range is refused with
  `m3_errorInvalid`, no misuse counted and the world left as it was.
  Every world the API builds still restores, and no golden line moves
  ([#114](https://github.com/Rawframe-Project/maul3d/pull/114),
  [GHSA-mg76-rhjf-fr34](https://github.com/Rawframe-Project/maul3d/security/advisories/GHSA-mg76-rhjf-fr34)).

## [0.5.0](https://github.com/Rawframe-Project/maul3d/compare/v0.4.0...v0.5.0) (2026-10-26)

### Changed

- **Breaking: every id pool keeps 32-bit generations, and the snapshot
  format is 4.** A slot retires at its last generation rather than
  wrapping, and with 16-bit generations a pool allowed only
  `capacity × 65536` creates over a world's life: a 1000-slot pool
  creating and destroying 1000 objects a second ran out after about 18
  hours. A pool of capacity n now makes n × 2^32 objects, about 136
  years in that case. All 11 pools change, the internal hull, mesh,
  height field and voxel pools included, and so do the generations
  stored for a character's ground body, a vehicle's chassis and soft
  body anchors. Public ids, the API and the ABI are unchanged. A
  format 3 snapshot, or a replay container that starts with one, is
  refused; take snapshots again with this release. Every golden hash
  except the journal tape's moves, because the world hash covers the
  wider generations
  ([#92](https://github.com/Rawframe-Project/maul3d/pull/92)).

### Fixed

- Joints keep their hold on very heavy bodies and long arms. A joint
  block whose float determinant underflowed to zero now takes the
  scaled solve, and the point block and the joint row pair are built
  and solved in double when float loses their mass term. A
  ball-and-socket or hinge on a 1000 m arm now holds its pivot within
  half a millimetre at every angle measured, 0° to 60°, where it fell
  freely or was flung 2 km. Hung cubes of 8e16 kg and more and welded
  cubes from 8e9 kg stay held, and rolling resistance works at
  4.2e12 kg. The guide states the limit that remains, `mass * arm^2 / moment` below about 1e15. A slider on
  a 1000 m arm holds again at 30° below its axis and above it, where it
  was flung hundreds of metres; it still sags about 2 m, and is still
  flung at 45° and 60° below its axis
  ([#96](https://github.com/Rawframe-Project/maul3d/issues/96)).
  Results of ordinary systems are unchanged bit for bit. Long-arm
  joints cost up to about 22% more instructions, and ordinary joint
  chains within 3%
  ([#97](https://github.com/Rawframe-Project/maul3d/pull/97)).

### Security

- The contact reduction's picks always stay within the candidate
  points, for every caller: plane against hull, hull faces, meshes and
  triangle clipping. The points kept are unchanged wherever the old
  picks stayed in range
  ([#103](https://github.com/Rawframe-Project/maul3d/pull/103),
  [GHSA-6vg5-vpc9-p7cw](https://github.com/Rawframe-Project/maul3d/security/advisories/GHSA-6vg5-vpc9-p7cw)).

## [0.4.0](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.4.0) (2026-10-25)

### Changed

- **Breaking: the API and replay refuse magnitudes past fixed limits.**
  Every value a call or a recorded op takes is bounded, so every product
  the step forms from them stays finite. A call past a limit refuses
  with `m3_errorInvalid` (a create returns the null id), counts one
  misuse, journals nothing and changes nothing, and replay refuses the
  same values through the same checks. Among the limits: speeds within
  1e5 m/s and rad/s per component (a kinematic body's linear speed
  within 1e10 m/s), gravity within 1e4 m/s^2, frequencies within 1e5 Hz,
  dimensionless ratios within 1e4, step lengths from 1e-4 to 10 s,
  forces and torques within 1e20, and on a dynamic body every
  mass-bearing shape at least 1e-6 kg with every principal moment at
  least 1e-12 kg m^2 and the body at most 1e20 kg. The guide's
  "Magnitude limits" chapter and the header docs list every limit per
  call. A body holding static-only scenery cannot leave static, and a
  teleport or a type change cancels a pending servo target
  ([#81](https://github.com/Rawframe-Project/maul3d/pull/81)).
- **Breaking: `m3Shape_SetDensity` always rebuilds the body's mass.** It
  takes no `updateBodyMass` argument, and its journal record shrinks
  from 16 to 12 bytes. A body's mass, center and inertia are now always
  derived from its type and shapes
  ([#82](https://github.com/Rawframe-Project/maul3d/pull/82)).
- **Breaking: the snapshot format is 3.** Mass, center, inertia and
  extents are rebuilt on restore rather than stored, bit for bit as the
  source world had them, and a format 2 snapshot is refused
  ([#82](https://github.com/Rawframe-Project/maul3d/pull/82)).
- On 32-bit x86 the library is built with SSE2 math
  (`-msse2 -mfpmath=sse`), so it needs a processor with SSE2, and every
  build now leaves trapping math at the compiler's default, from the
  family's compiler flags. On AVX2 the solver's min and max are one
  instruction each, with the same bits. Every golden scene and bench
  hash is unchanged on x64 and i686, with GCC and Clang
  ([#85](https://github.com/Rawframe-Project/maul3d/pull/85)).

### Fixed

- Restore accepts only what a world built through the API could hold.
  It refuses any value past the limit its create or setter keeps, a
  position past 1e18 m, a dynamic body whose shapes break the mass
  floors or limit, and a contact manifold with a float that is not
  finite. The step holds every body and soft particle within 1e18 m and
  a loaded warm start within a limit. Every ordinary impulse keeps its
  bits, and every golden scene's result is unchanged; only the snapshot
  and journal byte hashes moved with the formats
  ([#82](https://github.com/Rawframe-Project/maul3d/pull/82)).
- The step keeps every dynamic body, particle and joint row within
  1e5 m/s and rad/s after the warm start, restitution and the soft-body
  pass, and caps a joint row's correction speed there, so an error of
  any size closes no faster than a body may move. A body's inverse
  inertia is exact at any scale
  ([#76](https://github.com/Rawframe-Project/maul3d/pull/76)).
- The gyroscopic step and the solver's small inverses (the contact
  tangent pair, the joint row pair and the 3x3 solve) solve at unit
  scale when the direct result is not finite or the determinant is not
  a normal float, instead of dropping the term or giving zero. Every
  ordinary system goes through the same operations and gives the same
  bits, and every golden and bench hash is unchanged
  ([#79](https://github.com/Rawframe-Project/maul3d/pull/79),
  [#80](https://github.com/Rawframe-Project/maul3d/pull/80)).
- Replay applies each op's public checks: the sleep controls, waking a
  body, a hull's points, tank commands, joint targets and voxel edits
  are refused on replay exactly where their calls refuse them, and the
  journal reader checks each record's length as the replay reader does.
  A soft lattice def is refused, by the call and on replay, when any one
  of its counts passes the particle cap
  ([#86](https://github.com/Rawframe-Project/maul3d/pull/86)).

## [0.3.0](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.3.0) (2026-10-25)

### Changed

- **Breaking: a character owns its body and capsule.** Queries report a
  character's capsule like any shape, and `m3Shape_GetBody` gives its
  body, so a program could destroy, retype or reshape either one, or add
  a shape to the body, while the character lived on, which the character
  does not support. `m3DestroyShape`, `m3DestroyBody`, `m3Body_SetType`,
  `m3Shape_SetSphere`, `m3Shape_SetCapsule` and a shape create on the
  character's body now refuse them with `m3_errorInvalid`, count a
  misuse and change nothing; replay refuses the same ops in a tape.
  Destroy the character instead: that still takes its body and capsule
  with it, and `m3Character_SetStance` remains the way to resize it.
  Replay also refuses a body type the public call refuses (outside
  static, kinematic and dynamic); it used to set any byte.
  ([#73](https://github.com/Rawframe-Project/maul3d/pull/73))

### Fixed

- **Restore refuses a snapshot whose structures this engine could not
  have written.** It checked each snapshot block on its own
  (indices in range, flags, finite floats) but not the structures the
  blocks form together. It now also checks, before any byte lands: the
  id pools, the body to shape and joint lists, the broadphase tree, the
  contact pairs, shared content and its reference counts, and the
  records of characters, vehicles, soft bodies and joints. Such a
  snapshot is refused with `m3_errorInvalid` like every other restore
  refusal, and the world is left as it was. Nothing is rebuilt, so
  restored worlds still resimulate bit for bit, and every snapshot this
  engine writes still restores, also one taken between a call and the
  next step. The snapshot format is unchanged.
  ([#70](https://github.com/Rawframe-Project/maul3d/pull/70))
- **`m3World_TestPoint` reports a point far from a voxel chunk as
  outside it.** The cell of a point's chunk-local coordinates is now
  bounded like every other grid-cell cast, and the library's other
  float-to-int conversions were checked the same way. No result changes
  for any value in range, and no golden or benchmark hash moved.
  ([#71](https://github.com/Rawframe-Project/maul3d/pull/71))

## [0.2.1](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.2.1) (2026-10-24)

### Changed

- **The soft body pass skips the shapes no particle can reach.** Each
  substep it tested every particle of every soft body against every
  shape in the world. It now first tests the box around a soft body's
  particles against each shape: a bounding sphere for spheres, capsules,
  voxel chunks, meshes and height fields, and a separating face for
  hulls. Planes are always tested. Each test keeps a stated rounding
  margin, so a skipped pair is one the projection would leave alone. A
  bench scene of four cloths and two jellies among 2000 static shapes 40
  to 90 m away runs on 3.57 billion instructions instead of 282.1
  billion, 79 times fewer. The skip changes no result: hashes,
  snapshots and replays are the same with it as without it, and there is
  no API change. ([#47](https://github.com/Rawframe-Project/maul3d/pull/47))
- **The API reference lives on the documentation site.** The README and
  the Godot binding's README link
  https://rawframe-project.github.io/maul3d/api.html, which is built from
  the headers. The committed `docs/api.md`, which showed an older API, is
  gone. `m3World_Hash`'s doc now lists what the hash covers and what it
  leaves out: mesh geometry and height field samples are not hashed.
  `m3Counters.voxelEditsRefused` is documented as a counter that is
  neither hashed nor snapshotted.
  ([#46](https://github.com/Rawframe-Project/maul3d/pull/46))

### Fixed

- **Soft body particles collide with thin mesh triangles and with
  triangles that repeat a corner; they used to pass through.** On a
  triangle well under a millimetre wide, the closest point could come
  out up to a metre from a particle a few centimetres away, so the
  particle was not pushed. A triangle whose first two corners are one
  vertex gave no closest point at all. On other triangles a result
  changes only where the point lies within rounding of an edge, and no
  golden or bench result moved.
  ([#48](https://github.com/Rawframe-Project/maul3d/pull/48))

## [0.2.0](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.2.0) (2026-10-24)

### Added

- **32-bit x86 builds.** The `linux-i686-gcc-14` and
  `linux-i686-clang-20` presets build for i686 with
  `-m32 -msse2 -mfpmath=sse`, and CI runs both. A host's own i686 build
  needs those flags too: the library refuses to build with x87 float
  arithmetic. `base.h` adds `M3_ALIGN8`, which the public headers use to
  give 64-bit members 8-byte alignment.
  ([#41](https://github.com/Rawframe-Project/maul3d/pull/41),
  [#44](https://github.com/Rawframe-Project/maul3d/pull/44))

### Changed

- **Breaking, on 32-bit x86 only: the public ABI.** i686 hosts must
  rebuild against the new headers. The doubles and 64-bit integers of
  `m3Pos3`, `m3QueryFilter` and the body, character, soft body, vehicle
  and shape defs are now 8-byte aligned there, as on every other target.
  These public structs change size on i686:
  - `m3BodyDef`, 108 to 120 bytes
  - `m3CharacterDef`, 68 to 72
  - `m3ShapeDef`, 92 to 104
  - `m3VehicleDef`, 460 to 464
  - `m3WaterVolumeDef`, 76 to 80
  - `m3JointDef`, 216 to 224
  - `m3RayCastResult`, 52 to 56
  - `m3BodyMoveEvent`, 52 to 56
  - `m3FragmentEvent`, 68 to 72

  Every other public struct that holds an aligned member keeps its size
  and changes only its alignment, from 4 to 8. An i686 tape recorded
  with 0.1.x is refused with `m3_errorInvalid` when it holds one of the
  twelve journal records whose size changed: a body, character, vehicle,
  water volume or joint create, any shape create, a filter change, or a
  force or impulse at a point. Other i686 tapes, and every i686
  snapshot, still load. On x86-64, arm64, Windows and wasm nothing
  changes but tape padding (below): existing tapes and snapshots load as
  before.
  ([#44](https://github.com/Rawframe-Project/maul3d/pull/44))

### Fixed

- **Journal tapes have one layout on every target.** Before, a tape's
  records were laid out as the recording target laid out its structs,
  so a tape recorded on i686 was refused on x86-64 and the other way
  round. Every journal record and every type a snapshot walks now has
  its x86-64 layout on every target, and the build checks each size and
  member offset, so a target that would lay one out otherwise fails to
  compile. The formats are little-endian, and a big-endian target fails
  to build.
  ([#44](https://github.com/Rawframe-Project/maul3d/pull/44))
- **A tape's padding bytes are always zero, on every target.** A create
  copied the caller's def into its record whole, so the tape's padding
  bytes held whatever the host left in the def's padding. Records now
  copy each def member by member into zeroed storage. Replay never read
  that padding, so worlds are unchanged, but the bytes of a tape can
  change for a host that left anything there, and the same calls now
  write the same tape.
  ([#44](https://github.com/Rawframe-Project/maul3d/pull/44))
- **The misuse and busy counters are atomic on 32-bit x86.** Their
  64-bit atomics were 4-byte aligned on i686: clang could not make them
  lock-free and the build did not link, and under GCC they were not
  guaranteed atomic. Both counters are now 8-byte aligned on every
  target.
  ([#41](https://github.com/Rawframe-Project/maul3d/pull/41))
- **A 32-bit build no longer gets AVX2.** The AVX2 backend was chosen
  from the host's processor name, so an `-m32` build on an x86-64 host
  was built for AVX2. It is now chosen only for 64-bit builds.
  ([#41](https://github.com/Rawframe-Project/maul3d/pull/41))

## [0.1.1](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.1.1) (2026-10-24)

### Added

- **`m3Counters.voxelEditsRefused`.** A chunk's surface holds at most
  2048 merged boxes, the checkerboard's count. An edit whose surface
  would pass that bound changes nothing, journals nothing and counts no
  misuse. It counts here instead, and `m3VoxelChunk_ClearBox` returns -1.
  An explosion skips that chunk's carve and still applies its impulses.
  A chunk create past the bound is refused with `m3_errorCapacity`, a
  snapshot chunk past it with `m3_errorInvalid`, and a replayed edit past
  it refuses the replay, which leaves the world as it was. No grid
  measured so far reaches the bound. The field is a counter, not
  state: it is not hashed, and a restore or a replay's back-out leaves
  it as it is. A program that wants to know whether an edit landed can
  compare it before and after.
  ([#38](https://github.com/Rawframe-Project/maul3d/pull/38))

### Changed

- **Voxel memory is reserved per chunk slot.** A voxel slot takes about
  84 KB for its collision tree when its first chunk is created, and
  keeps it for later chunks in that slot. Every world also takes about
  88 KB at creation: a 76 KB build scratch and a 12.5 KB edit staging
  copy. `m3CreateVoxelChunkShape` returns `m3_errorCapacity` when the
  allocator refuses the slot's tree, with the world as it was. A restore
  takes the tree for each live chunk slot that has none yet, and returns
  `m3_errorCapacity` when refused. `m3MemoryUsage.contentBytes` counts
  the slot trees. A replay's up-front headroom no longer counts voxel
  surfaces, only arrays sized by the mesh, shape and voxel capacities.
  Budget 84 KB per voxel slot a program fills, on top of the
  world's 88 KB.
  ([#38](https://github.com/Rawframe-Project/maul3d/pull/38))
- A mesh shape's create takes a build scratch sized by its triangle
  count rather than for 65535 triangles, so it needs less temporary
  memory. Mesh trees and every hash stay the same.
  ([#38](https://github.com/Rawframe-Project/maul3d/pull/38))

### Fixed

- **The same bits in any host's floating-point setting.** Every public
  function that computes now runs in the library's own setting (round to
  nearest, subnormals kept, every exception masked) whatever setting the
  calling thread has, and gives the thread its setting back on return,
  sticky exception flags included on x86. Before, a host that ran its
  threads with flush-to-zero, denormals-are-zero or another rounding
  mode got different results from the same calls. Host code runs in the
  host's setting: the allocator, the task hooks and the debug draw
  callbacks. The pre-solve callback runs in the library's setting,
  since its answer decides which contacts the solver keeps. Each range
  a task hook runs enters the library's setting on whatever thread the
  host gives it. A program changes nothing.
  ([#35](https://github.com/Rawframe-Project/maul3d/pull/35))
- **Voxel edits no longer fail for memory.** A set, a clear, a box
  clear, an explosion's carve or the fracture a clear causes used to
  rebuild the chunk's collision tree with memory from the allocator.
  When the allocator refused, the edit still landed and was journaled,
  but the chunk stopped colliding and answering queries until a later
  edit or restore. A replay with memory then diverged from the
  recording. Edits now rebuild in storage reserved ahead of them and ask
  the allocator for nothing.
  ([#38](https://github.com/Rawframe-Project/maul3d/pull/38))

## [0.1.0](https://github.com/Rawframe-Project/maul3d/releases/tag/v0.1.0) (2026-10-24)

### Changed

- **Breaking: the family API shape.** `m3CreateWorld` returns
  `m3Result` and hands the world back through an out parameter, and
  every call takes the world first; readers take `const m3World*`.
  `m3WorldId`, `m3World_IsValid`, `m3Body_GetWorld`, `m3Shape_GetWorld`,
  `m3Joint_GetWorld`, `m3SetAllocator`, `m3SetAssertHandler` and
  `m3LastResult` are removed; the allocator is part of `m3WorldDef`,
  which begins with `internalValue, version` and loses `workerCount`.
  Every create and destroy returns `m3Result`, with the id in an out
  parameter (null on failure). A destroy of a stale id returns
  `m3_errorStale`, and a destroy of the null id returns `m3_errorInvalid`.
  Ids are `{index1, generation}`. Snapshots, restores, the journal calls
  and the replay container codec return `m3Result`, and
  `m3World_RebuildBroadphase` does too. Journal tapes recorded with
  0.0.1 no longer replay, and the replay container is version 2.
  ([#13](https://github.com/Rawframe-Project/maul3d/pull/13))
- **Breaking: hulls.** Hulls are built from welded points (points
  within 512 QuickHull tolerances of an earlier point, about 1e-3 of the
  summed extents) with planes worked in double precision, so a cloud of
  near-duplicate points now gives a valid hull. Hulls built from the
  same points can differ from 0.0.1's, so the hashes and trajectories of
  scenes with hulls change. Snapshots are format 2: `m3World_Restore`
  refuses format 1, and replay files that hold one, with
  `m3_errorInvalid`.
  ([#34](https://github.com/Rawframe-Project/maul3d/pull/34))
- **Breaking: the world hash** now covers every id pool's identity, a
  height field shape's grid, a body's gravity scale and dampings, a
  joint's limits, motor and collide-connected flag, and a mesh's painted
  materials, so state the step reads can no longer differ under equal
  hashes. Every world's hash changes.
  ([#22](https://github.com/Rawframe-Project/maul3d/pull/22))
- **Breaking: refusals.** Arguments the engine cannot simulate are now
  refused at creation with `m3_errorInvalid`, and they count as misuse.
  This covers coordinates, half extents and local positions beyond 1e4,
  densities above 1e6, non-finite joint limits and rope lengths, soft
  body pressure above `M3_SOFTBODY_MAX_PRESSURE`, and the other bounds
  the headers list. A stale id or a refused argument counts as misuse in
  every call. A writer called while `Step` or `Draw` runs changes
  nothing and counts as misuse.
  ([#14](https://github.com/Rawframe-Project/maul3d/pull/14),
  [#19](https://github.com/Rawframe-Project/maul3d/pull/19))
- **Breaking: what a restore or replay accepts.** `m3World_Restore`
  leaves the world unchanged and returns `m3_errorInvalid` for content
  the builders would not make (hull planes, mass and vertices; height
  field and mesh content), and `m3_errorCapacity` when the allocator
  refuses. Before, it could land such content or leave the world half
  restored. `m3World_ReplayJournal` refuses an op the public call would
  refuse. It returns `m3_errorCapacity` with the world as it was when
  memory runs out. To do that it reserves its memory up front, so a
  replay that fit a tight allocator before can now be refused before any
  op runs.
  ([#27](https://github.com/Rawframe-Project/maul3d/pull/27),
  [#29](https://github.com/Rawframe-Project/maul3d/pull/29),
  [#30](https://github.com/Rawframe-Project/maul3d/pull/30),
  [#33](https://github.com/Rawframe-Project/maul3d/pull/33))
- The library is built as C23 and needs GCC 14 or Clang 19 or newer.
  On Windows it is built with clang-cl. The public headers stay C17 and
  C++17, and MSVC's cl still compiles them. A shared library's
  SOVERSION is the whole version, and the CMake package accepts only its
  exact version, since before 1.0 any release may change the ABI.

### Fixed

- A mesh or voxel chunk whose tree cannot be built is refused with
  `m3_errorCapacity`, where before it was created and collided with
  nothing.
- An explosion applies to shapes in slot order, so the result no
  longer depends on the broadphase's internal order.
- The broadphase rebuild takes its scratch memory before recording
  itself, and records nothing when that fails.
- Two joints that can never both hold no longer risk turning the world
  to NaN. Every joint row holds its accumulated impulse within a bound
  no ordinary scene reaches.
- Replaying a damaged journal no longer reads a body def flag holding a
  byte other than 0 or 1, which was undefined behavior. A mesh's
  materials are recorded without an allocation.
- A damaged snapshot whose voxel chunk count disagrees with its
  occupancy bits is refused.
