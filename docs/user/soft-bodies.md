# Soft bodies

A soft body is a set of particles held together by distance
constraints: a rope, a sheet of cloth, a block of jelly or a mesh of
tetrahedra. Its particles fall, collide with the world's shapes and
with other soft bodies, hang from pins and bodies, and blow in the
wind. A world holds `softBodyCapacity` of them (2 by default).

## A rope

```c
m3SoftBodyDef def = m3DefaultSoftBodyDef();
def.position = (m3Pos3){0.0, 5.0, 0.0}; // the lattice's lowest corner
def.countX = 10;                        // ten particles along x
def.countY = 1;
def.countZ = 1;
m3SoftBodyId rope;
m3Result result = m3CreateSoftBody(world, &def, &rope);
if (result == m3_success)
{
    result = m3SoftBody_PinParticle(world, rope, 0); // hang it by one end
}
```

`m3CreateSoftBody` lays out a lattice of `countX` by `countY` by
`countZ` particles, `spacing` apart, from `position` upward along each
axis: one row is a rope, one layer a sheet, more a block. Particle
`x + countX * (y + countY * z)` sits at lattice point (x, y, z). Each
particle is joined to its neighbours along the axes and across the
diagonals of each lattice face.

The defaults are a 4 by 4 by 4 lattice at 0.25 m spacing, particles of
0.1 kg and radius 0.05 m, rigid constraints, and gravity at full scale:

| Field | Meaning |
|---|---|
| `countX`, `countY`, `countZ` | Particles along each axis, each at least 1; at most `M3_MAX_SOFTBODY_PARTICLES` (512) in all. |
| `spacing` | The rest distance between neighbours. |
| `particleMass` | Each particle's mass, kg. |
| `compliance` | How far the constraints give under load; 0 holds them rigid. |
| `radius` | Each particle's collision radius. |
| `gravityScale` | The share of world gravity the particles feel. |
| `bendCompliance` | Above 0, adds a tether between every particle and its second neighbour along each axis, which resists folding; smaller is stiffer. 0 adds none. |
| `pressure` | Above 0, holds the lattice's volume at this multiple of its volume at creation: 1 keeps it, 2 inflates it toward double, at most 100. Stiff edges hold against it, and one substep at most doubles the volume, so a stiff lattice under a high pressure ends below it: one of 5 x 5 x 5 at 2.4 times its volume with a `compliance` of 0 under any pressure of 2.5 or more, whatever the substeps, and at 3.4 times with 1e-4 under 5 at 4 substeps. A larger `compliance` brings it closer, and so do more substeps if it is above 0. Every count must be at least 2. |
| `maxDeviation` | Above 0, keeps every particle within this distance of where it was created. |
| `userData` | The host's own value. |

A lattice may have at most `M3_MAX_SOFTBODY_EDGES` (5120)
constraints. The create refuses a bad field with `m3_errorInvalid`,
and a count, size, mass or position past its bound with
`m3_errorLimit`; the header lists each.

## Tetrahedral bodies

`m3CreateTetSoftBody` builds a soft body from points the host gives,
relative to `def->position`, and tetrahedra, four point indices each.
Its constraints are the tetrahedra's edges, and each tetrahedron also
keeps its volume at creation, so the body squashes and springs back
like rubber rather than collapsing. It takes 4 to 512 points and 1 to
`M3_MAX_SOFTBODY_TETS` (1024) tetrahedra. A tetrahedron that is flat,
inside out, names a point twice or names one out of range is refused
with `m3_errorInvalid`. The lattice fields do not apply: the counts and
spacing are not read, and `bendCompliance` and `pressure` must be 0.

## Pins and anchors

- `m3SoftBody_PinParticle` fixes a particle where it is.
- `m3SoftBody_AnchorParticle` attaches a particle to a body, at the
  particle's current position in the body's frame. The particle then
  moves with the body, and the pull of the rest of the soft body acts
  on a dynamic body at that point, so cloth hung from a swinging beam
  slows the beam. If the body is destroyed, the anchor lets go. While it
  is only disabled, the anchor holds: the cloth hangs from where the
  body is, though a joint rests meanwhile and holds nothing.
- `m3SoftBody_AnchorToSoftBody` joins a particle of one soft body to a
  particle of another. It lets go when either soft body is destroyed.

A soft body holds at most `M3_MAX_SOFTBODY_ANCHORS` (32) anchors, its
anchors to bodies and its joins to other soft bodies together; a join
counts against the soft body in the lower slot. An anchor past a full
table is refused with `m3_errorLimit` and counts no misuse.
`m3DestroySoftBody` removes the soft body with its anchors and joins.

`m3SoftBody_GetParticleCount` and `m3SoftBody_GetParticlePosition`
read the particles back.

## What a step does

Each substep, once the bodies have moved in it, and for each soft body in
slot order, the step:

1. moves every free particle by its velocity, gravity and any pending
   explosion kick, capped at the world's speed limit, then by the wind
   and the water, which come after the cap: in dense water the lift can
   carry a particle past the limit within one substep, and the next
   substep caps its velocity again;
2. satisfies the constraints in a fixed order and then in that order
   backwards, so that rounding cannot build up in them, then the
   `maxDeviation` limit and the tetrahedra's volumes. A body under
   pressure takes the pressure instead, is then turned back by what its
   constraints have turned it, since they push against each other for
   good and would spin it up, and comes to its limit last. A turn that
   something else gave it stays: it swings and tumbles on, where one
   without pressure slows down;
3. pushes each particle out of the shapes it overlaps, and those shapes'
   dynamic bodies away from it. All that pushes one body in a substep
   shares one momentum, however many shapes, particles and soft bodies
   touch, so no body is thrown faster than one blow could throw it.

Then it separates touching particles of different soft bodies, each pair
of bodies once and in slot order, and satisfies the joins between them.

Last the contacts and joints of the pushed bodies answer, and the
particles push once more, a few times over. So a light crate between a
jelly and the ground stands still and hands on the jelly's weight, and
what holds a body feels what a soft body does to it: a motor slips under
more than its force, a spring gives way, and a joint breaks at its limit.
Contact data does not show it: `normalImpulses` of the contact under that
crate has the crate's own weight in it, as before 1.15.0, and not the jelly's.

An anchored particle is where its body is. What the constraints would
move it by, they move the body by, as much as its mass and inertia allow
there, and so does another soft body that touches it or is joined to it.
Two particles that are joined do not collide with each other.

Every loop runs in a fixed order, so a soft body is as deterministic as a
rigid one.

A particle collides with every shape in the world except sensors and
shapes on disabled bodies: planes, spheres, capsules, boxes, hulls,
meshes, height fields and voxel chunks. Collision filters do not apply
to particles. An anchored particle collides with no shape: it goes where its
body goes, also through a wall when it stands out from the body. Against a
shape, a particle takes that shape's friction.
A particle pushed out of a dynamic body pushes the body back, and the
two share the way by their masses, so a block of jelly has weight on a
crate and a light crate is not thrown by a heavy jelly. A sleeping body
that a soft body touches or hangs on moves from the next step on; in that
one it stands as the ground does, and what it takes of the push is lost. Two
particles of different soft bodies collide at the sum of their radii,
with a fixed friction (0.5 in release 1.0.0).
Particles of the same soft body never collide with each other: its
constraints hold it apart.

## Wind

`m3World_SetWind` sets a wind that blows soft body particles, and rigid
bodies once `m3World_SetWindDrag` gives it a drag ([bodies and
shapes](bodies-and-shapes.md#wind)). Each particle is drawn toward the wind's
velocity at a fixed rate (0.5 per second in release 1.0.0). The wind's speed swings by
`gustScale` of itself at `gustHertz`, and the swing's phase is part of
the world's state: a snapshot carries it, so a rollback resumes the
same gust. A speed of 0 turns the wind off. `m3World_GetWind` reads the
settings back, and `m3World_GetWindVelocity` the velocity the next step
blows toward, gust included, for foliage, cloth and particles to follow.

## Things to know

- A sheet of particles is a grid of spheres, so a rigid body about the
  size of the gaps between them can push through it when the sheet
  stretches. Use more particles or a larger radius, or put a thin box
  behind the sheet, where it must hold.
- A sheet stretches under its own weight even with `compliance` 0, the
  less the more substeps the step takes. The most stretched edge of one
  of 16 by 16 particles that hangs from two corners is 36 % longer at 2
  substeps, 11 % at 4 and 3 % at 8.
- A solid stretches too where it hangs from a few points or sticks out
  from one held end. At 2, 4 and 8 substeps the worst edge of a plate of
  16 by 16 by 2 that hangs from its corners is off its length by 22, 6
  and 1.6 %, and that of a beam of 40 by 3 by 3 held at one end by 84, 63
  and 9 %.
- Soft bodies take time: about 0.1 ms a step for a ragdoll with a cape of 96
  particles, on one thread of a Ryzen 9 9950X, and more threads do not help
  them.
- Positions carry no orientation, so a rope resists bending, with
  `bendCompliance`, but not twisting.
- A perfectly symmetric setup stays symmetric: a rope standing exactly
  on its end balances there, because nothing in a deterministic step
  breaks the symmetry. Tilt it a little in a real scene.
- Creating, destroying, pinning and anchoring soft bodies, and setting
  the wind, are journal operations. Every particle's current and
  previous position, which give its velocity, the constraints, the
  anchors and the wind are part of a snapshot and of the world hash.
