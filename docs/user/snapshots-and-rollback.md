# Snapshots and rollback

A snapshot is the whole simulation in a byte buffer. Restoring it puts
a world back exactly where it was, and the world then steps to the same
bits it would have reached anyway. Rollback netcode, instant replays
and save states are built on that.

## Taking and restoring a snapshot

```c
int64_t size = m3World_GetSnapshotSize(world);
uint8_t* buffer = malloc((size_t)size);
int64_t written = 0;
m3Result result = m3World_Snapshot(world, buffer, size, &written);
```

The world steps on; when a correction arrives, it goes back:

```c
if (result == m3_success)
{
    result = m3World_Restore(world, buffer, written);
}
free(buffer);
```

`written` is the snapshot's own length: what is in the world, and nothing
for the room left in it. Keep and send that many bytes, not the whole
buffer.

`m3World_GetSnapshotSize` gives the most a world's snapshot takes with
the meshes, hulls and height fields it has now, however many bodies,
pairs and tree nodes come into use, so a buffer of that size always fits.
It is far more than most snapshots take: 4.4 MB for a default world whose
snapshot may be a few kilobytes. And a snapshot zeroes the rest of its
buffer, up to the capacity you name or that size, so that nothing else of your memory
goes out with it. A game that takes one each frame keeps a buffer of its own size, and makes
it larger when the world outgrows it. A capacity of 0 asks for the exact
length:

```c
int64_t room = 0;
uint8_t* frame = NULL;
int64_t length = 0;
m3Result kept = m3World_Snapshot(world, frame, room, &length);
if (kept == m3_errorCapacity)
{
    (void)m3World_Snapshot(world, NULL, 0, &length); // asks how much it takes
    room = length + length / 4;                      // and some to grow into
    free(frame);
    frame = malloc((size_t)room);
    kept = m3World_Snapshot(world, frame, room, &length);
}
```

A buffer the snapshot does not fit in is refused with
`m3_errorCapacity`, which counts no misuse. Any failed snapshot leaves
the length at 0, but for that question, and zeroes the buffer, so no part
of it reads as a snapshot.

Restore works in place, into a world with the same capacities as the
one that wrote the snapshot. Worlds of different capacities are
different shapes of state, and restore refuses them. The buffer may be
longer than the snapshot in it, whose header says where it ends: a
program written for 1.12, whose snapshots were as long as
`m3World_GetSnapshotSize` said, may keep that many bytes and restore them
all: what lies behind the snapshot is zero and is not read. It only stores
more than it needs.

## What a snapshot holds

Everything that decides what the next step does: every body, shape,
joint, character, vehicle, soft body, water volume and voxel chunk;
the hulls and meshes their shapes use; the id pools with their free
lists and generations, so an id taken before a snapshot names the same
object after a restore, and the next create gets the same id it would
have; the contact pairs with their stored impulses;
the broad-phase tree and how worn it is, so a restored world rebuilds
it on the same step; sleep state; the world's settings; the wind's
phase; the step counter.

Four things are left out on purpose:

- **What is not in use.** A place of a pool that no create has reached
  holds nothing, and a snapshot does not carry it. Destroyed objects
  leave their places behind, so a world that once held 1,000 bodies
  writes 1,000 places until a restore or a new world takes them back.
- **The worker count.** A snapshot taken while stepping on eight
  threads restores into a world stepping on one, and the two go on to
  the same bits. How many threads step a world is not its state.
- **Derived data.** What follows from content alone, such as each
  mesh's tree and each body's mass, centre and inertia, is rebuilt on
  restore by the same functions that built it.
- **Events.** Contact, sensor, hit and fragment events describe the
  last step. A restore clears them.

## What restore refuses

A snapshot is read by the releases of the minor version that wrote it,
built with the same settings, and one of 1.12.1 by 1.13 as well, as long
as a release computes the same results. Its header carries the writer's
`M3_ABI_VERSION`, the format number, and a hash of the solver revision,
the float sizes and the floating-point policy. A snapshot from another
minor version, from a build of other settings, or from before a release
that changed what a step computes is refused with `m3_errorVersion`. A world of other capacities, a
truncated buffer or a damaged one is refused with `m3_errorFormat`.

Restore treats the bytes as untrusted. Before it changes anything it
checks every block: indices, counts, flags and finite values; then the
structures as wholes, the id pools, the lists that tie bodies to
shapes and joints, the broad-phase tree, the contact pairs, the shared
hulls and meshes with their reference counts, and every character,
vehicle, soft body and joint record. Any value past the limit its
create or setter keeps is refused too ([the magnitude
limits](limits.md#magnitude-limits)). A snapshot the engine could not
have written is refused with `m3_errorFormat`, and the world is left
exactly as it was. A refusal of the bytes counts no misuse; a world
that accepts a snapshot steps, queries and snapshots like one built
through the API.

A snapshot is a save state for rollback and replay, not an archive.
There is no migration between versions: keep the game's own state, not
snapshots, across an upgrade.

## Size

Snapshot sizes are 64-bit and have no limit of their own: a world
that fits in memory can be snapshotted. What is promised is that
`m3World_GetSnapshotSize` is enough for it; ask it rather than computing
one.

As a guide for budgets, in 1.13.0 an empty world takes 1 KB, and each
thing in use adds to it, on every target the same:

| In use | Bytes |
|---|---|
| a body with a sphere | 363, and 72 or 144 for the tree over it |
| a pair of shapes that are close | 196 |
| a joint | 427 |
| a vehicle | 697 |
| a hull of 64 vertices and 124 faces, however many shapes share it | 5,800 |
| a voxel chunk | 12,817 |
| a soft body | 99,655 |
| a mesh of 65,535 vertices and 65,535 triangles | 1.31 MB |
| a native height field of 255 by 255 samples | 260 KB |

So 1,000 crates in heaps take 0.8 MB. Before 1.13.0 a snapshot held
every place of the capacities, used or not: 9 MB for a world made for
4,096 bodies, one crate in it or 4,000. A later release may change these
sizes, and the format's number changes with them.

On a 32-bit target, `m3World_Restore`, `m3World_StartJournal`,
`m3World_ReplayJournal` and the replay container calls refuse a size
past `SIZE_MAX` with `m3_errorInvalid`, before they form a pointer.

## One layout everywhere

A snapshot, like a journal tape, is little-endian, with every value
laid out as on x86-64, eight-byte values eight-byte aligned. The build
pins the size and member offsets of every type a snapshot carries, so
a compiler that would lay one out differently fails the build rather
than write another format. A snapshot written on any supported target
restores on any other. [The state formats](../internals/state-formats.md)
describe the bytes.

## Rollback networking

The bit-exact promise makes the classic rollback recipe work exactly
as written:

1. Send only inputs, never state. Each peer sends its inputs for each
   frame.
2. Keep a snapshot of the last frame whose inputs have all arrived.
3. Step on past it, guessing the inputs that have not arrived; an
   empty input is the simplest guess.
4. When a late input arrives, restore that snapshot, apply the inputs
   now known, and step forward to the present again.
5. Compare `m3World_Hash` between peers at agreed frames. Equal hashes
   prove the peers agree; a difference shows the frame where they
   parted, and `m3replay diff` names the bodies that carried it.

`tools/m3lockstep` runs this recipe as a program: an online peer that
predicts and rolls back, against an offline peer that steps only on
inputs it has, over a link that delays each input by one to four
frames at 60 Hz, for 300 frames. Every 60 frames it checks that both
peers hold the same hash, and it fails when they do not; CI runs it
on every change. In release 1.0.0 a run rolls back 303 times, at most
four frames deep. Input delay, the rollback
window and how to guess inputs are the host's choices; the engine's
part is that the same inputs give the same bits.
