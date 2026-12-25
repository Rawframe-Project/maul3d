# State formats

maul3d writes three state formats: the snapshot (`m3World_Snapshot`), the journal tape (`m3World_StartJournal` to `m3World_StopJournal`) and the replay container (`m3EncodeReplay`). None of them is read across minor versions, but for one snapshot (below): a release of another minor version refuses them by their `abiVersion` with `m3_errorVersion`, and a format's number changes only in a minor release. Within a minor version the patch releases read each other's bytes, except that a snapshot carries the solver revision in its config hash (below), so a release that changed what a step computes refuses a snapshot written before it. A host keeps assets, not state, across an upgrade. maul3d writes no asset format.

## The state prefix

Every state format starts with the same 16 bytes, shared with maul2d, each a little-endian `uint32_t`:

| Offset | Field | Meaning |
|---|---|---|
| 0 | `magic` | Four ASCII bytes naming the library and the format. |
| 4 | `abiVersion` | The writer's `M3_ABI_VERSION`. A reader refuses any other value with `m3_errorVersion`. |
| 8 | `formatVersion` | The format's own number, bumped whenever its bytes change. A reader refuses any other value with `m3_errorVersion`. |
| 12 | `headerBytes` | The size of the whole header, this prefix and the format's own fields. The content starts there. A reader refuses any other value with `m3_errorFormat`. |

A reader checks in this order:
- Bytes shorter than the prefix, or with another magic, are not this format: `m3_errorFormat`.
- Another ABI version or format number means a release of another minor version wrote them: `m3_errorVersion`.
- Another header size, or bytes too short to hold the header, are corrupt: `m3_errorFormat`.
- The format's own fields follow. Another build hash is `m3_errorVersion`; another world shape is `m3_errorFormat`.

None of these refusals counts as misuse. A header embedded in another, such as a replay container's snapshot, is checked the same way, and the outer reader returns its refusal.

The golden lines that pin a format's bytes, the snapshot's and the tape's, hash them from offset 8, past the magic and the `abiVersion`. A separate check confirms that each `abiVersion` is this release's, so a version bump moves no line. No golden line hashes a replay container, the one format that embeds others' headers; one that did would zero each embedded `abiVersion` in the hashed copy, as maul2d does for its tape's snapshot.

## The headers

`src/state_prefix.h` holds each format's magic, number and header size, and `m3MakeStatePrefix` and `m3CheckStatePrefix` write and check the prefix for all three. A magic's four bytes are its name's letters in file order, so a hex dump of a snapshot starts `M3SN`; read as a little-endian `uint32_t`, that is `0x4E53334D`.

| Format | Magic | Number | Header | After the prefix |
|---|---|---|---|---|
| Snapshot | `M3SN` | `M3_SNAPSHOT_VERSION` | 168 bytes | `configHash` (`uint64_t`) at 16, the ten capacities (`int32_t`) at 24: bodies, shapes, meshes, joints, voxels, characters, vehicles, soft bodies, pairs, further manifolds; the snapshot's own size (`int64_t`) at 64; then the counts in use (`m3StateCounts`, 24 `int32_t`) at 72 |
| Journal tape | `M3JN` | `M3_JOURNAL_VERSION` | 16 bytes | nothing; the records start at 16 |
| Replay container | `M3RP` | `M3_REPLAY_VERSION` | 56 bytes | `finalHash` (`uint64_t`) at 16, then `snapshotBytes`, `journalBytes`, `stepCount` and `opCount` (`int64_t`) at 24, then the snapshot and the tape, each with its own header |

The snapshot's `configHash` covers what the bytes mean within one minor version: the format number, the solver revision, the sizes of a float and of a position, and the floating-point policy. A snapshot restores only into a world with the same ten capacities.

## A snapshot's blocks

The state table (`src/state_table.c`) lists every array of the state in the order the snapshot holds them, and the counts in the header say how much of each is there:

- An array over a pool's places holds those below the pool's high-water mark. No create has reached the others, so they hold what a new world's do, and a restore puts that back: zero, or -1 in the arrays marked `M3_STATE_LINK`.
- A pool's ring of free places holds its entries in the order they come back, whatever the ring's head. The head itself is state too, among the cursors beside the arrays.
- The pairs hold the ones in the list, and the tree its nodes up to the last one it has ever taken. The nodes behind it are the end of the free chain in ascending order.
- The content follows the arrays: one record for each mesh, hull and height field place in use, and the further manifolds where the world has ground in many pieces, their count first and then the entries.

The reader holds the counts against the world's capacities, then the size of all blocks against the buffer, before it reads or allocates by any of them. The cursors among the blocks have to say the same as the header. After the restore the world is the one that wrote the snapshot, the places never used included: its own snapshot is the same to the byte.

**The snapshot of 1.12.** Format 13 has a header of 64 bytes without size and counts, and holds every array, ring and table at the world's capacity (`m3StateLayout.whole`). This release reads it: the cursors say what is in use, the rest is passed over, and content in a place never used is refused. Its header names 1.12's ABI and the solver revision, so a release that changes what a step computes no longer reads it, and the code for it can go. Tapes and containers of 1.12 are refused.

A tape's records follow its prefix, each an `int32_t` op, an `int32_t` payload size and the payload. `m3World_StartJournal` writes the prefix when it starts, so a session of no op is 16 bytes, and a run of records cut at record boundaries behind that prefix is a tape too.

A container's reader checks its own prefix, then its sizes, then the embedded snapshot's prefix and the tape's prefix and records. The rest of the snapshot is checked by `m3World_Restore` when it is restored.
