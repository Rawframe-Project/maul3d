# Bodies and shapes

- [Bodies](#bodies)
- [Shapes](#shapes)
- [Forces and impulses](#forces-and-impulses)
- [Moving bodies by hand](#moving-bodies-by-hand)
- [Sleep](#sleep)
- [Materials](#materials)
- [Collision filters](#collision-filters)
- [Continuous collision](#continuous-collision)
- [World settings](#world-settings)

## Bodies

```c
m3BodyDef def = m3DefaultBodyDef();
def.type = m3_dynamicBody;
def.position = (m3Pos3){0.0, 2.0, 0.0};
def.motionLocks.angularX = true; // stays upright: no tipping about x or z
def.motionLocks.angularZ = true;
m3BodyId crate;
m3Result result = m3CreateBody(world, &def, &crate);
m3ShapeDef shapeDef = m3DefaultShapeDef();
shapeDef.density = 500.0f; // kg/m3
m3ShapeId box;
if (result == m3_success)
{
    result = m3CreateBoxShape(world, crate, &shapeDef, (m3Vec3){0.5f, 0.5f, 0.5f}, &box);
}
```

A body is **static** (never moves, and takes no velocity), **kinematic** (moves at the
velocity it is given and pushes dynamic bodies without being pushed)
or **dynamic** (moved by forces, contacts and joints). The default def
is a static body at the origin.

| Field | Default | Meaning |
|---|---|---|
| `type` | static | `m3_staticBody`, `m3_kinematicBody` or `m3_dynamicBody`. |
| `position`, `rotation` | the origin, identity | The pose. The rotation must be near unit length, and is stored at it. |
| `linearVelocity`, `angularVelocity` | zero | Within 1e5, or 1e10 m/s for a kinematic body's linear velocity. A static body's are zero: create refuses any other, and the velocity setters refuse a static body. |
| `gravityScale` | 1 | The share of world gravity the body feels. |
| `linearDamping`, `angularDamping` | 0 | Per-second slowing. |
| `enableBullet` | false | Continuous collision against moving bodies too. |
| `motionLocks` | none | Axes held still: a locked axis's velocity is zeroed every substep. |
| `enableSleep` | true | False keeps the body awake. |
| `sleepThreshold` | 0 | The resting speed; 0 uses the world's default of 0.05 m/s. |
| `enable` | true | False creates the body outside simulation and queries. |
| `enableFastRotation` | false | Lets the body spin past the world's angular speed cap. |
| `userData` | 0 | The host's own value. |
| `dominance` | 0 | In a contact with another dynamic body, the higher side cannot be pushed by the lower ([dominance](#dominance)). |

A dynamic body's mass, centre of mass and inertia come from its
shapes, each weighted by its density: `m3Body_GetMass`,
`m3Body_GetLocalCenter` and `m3Body_GetCentralInertia` read them. No
call sets them directly. A dynamic body with no shape weighs 1 kg.
`m3Body_SetName` gives a body a UTF-8 name of up to
`M3_MAX_BODY_NAME_BYTES` (31) bytes, for tools and logs.

### Dominance

A dynamic body with a higher dominance (`m3Body_SetDominance`, read
back by `m3Body_GetDominance`) cannot be pushed by a dynamic body with a
lower one: in their contact, the higher side acts as if it were static,
and static and kinematic bodies outrank every dynamic body. Enemies stop
shoving the player, and a boss stands firm in an avalanche of crates,
while each body keeps its own mass for falling, jumping and its joints.
Dominance changes contacts only; joints, sensors and queries are
unaffected, and bodies of equal dominance push each other as before.

## Shapes

A shape gives a body geometry. A body may carry many, each placed by
the def's `localPosition` and `localRotation`, so a compound body is
several shapes on one body; its mass adds them up about their
offsets.

| Create | Shape | Notes |
|---|---|---|
| `m3CreateSphereShape` | sphere | A centre and a radius. |
| `m3CreateCapsuleShape` | capsule | A segment and a radius; a segment of zero length is refused. |
| `m3CreateBoxShape` | box | Half extents; built as a convex hull. |
| `m3CreateCylinderShape` | cylinder | A prism of `2 * segments` vertices, built as a hull; segments clamp to 3 to 32, and 24 rolls smoothly at metre scales. |
| `m3CreateHullShape` | convex hull | The hull of 4 to 256 points, at most 64 vertices, 124 faces and 372 half edges. |
| `m3CreateMeshShape` | triangle mesh | Static bodies only; up to 65535 vertices and 65535 triangles, counter-clockwise seen from outside. |
| `m3CreateHeightFieldShape` | height field | Static bodies only; a grid of 2 to 255 samples per axis, `cellSize` apart, from the shape's origin on its body, four bytes per sample. |
| `m3CreateHeightFieldMeshShape` | height field as a mesh | The same grid, 2 to 32 samples per axis, built as a mesh. |
| `m3CreatePlaneShape` | plane | Static bodies only; an infinite half-space. |
| `m3CreateVoxelChunkShape` | voxel chunk | Static bodies only ([destruction](destruction.md)). |

Hulls and meshes with the same content are stored once and shared. A
shape created on a static body wakes every sleeping body it overlaps,
and a plane every sleeping body. A shape created on a sleeping body
leaves it asleep.
`m3Shape_SetSphere` and `m3Shape_SetCapsule` change a sphere or capsule
shape's geometry in place, one into the other included; the body's
mass follows, and everything around the old and the new bounds wakes.
Other shapes cannot be reshaped. `m3DestroyShape` removes a shape and
rebuilds its body's mass.

The geometry reads back: `m3Shape_GetSphere`, `m3Shape_GetCapsule` and
`m3Shape_GetPlane` return it as it was stored, `m3HullShape_GetVertices`
lists a hull's vertices, a box's and a cylinder's included,
`m3MeshShape_GetVertices` and `m3MeshShape_GetIndices` a mesh's,
`m3HeightFieldShape_GetHeights` a height field's samples and grid,
`m3VoxelChunkShape_GetVoxels` a voxel chunk's fills and payloads, and
`m3Shape_GetLocalPose` reads the shape's offset from its body.

`m3MeshShape_SetMaterials` paints a mesh: up to
`M3_MAX_MESH_MATERIALS` (8) materials, with friction, restitution,
rolling resistance and surface velocity each, and a material index per
triangle. A contact on a painted triangle uses that material in place
of the shape's own, so one level mesh can hold ice, tarmac and a
moving walkway. A contact that touches several triangles takes the
material of its first point.

`m3HeightFieldShape_SetMaterials` paints a height field the same way, a
byte per cell, so grass, rock and mud on one terrain differ. A cell
painted `M3_HEIGHTFIELD_HOLE` is a hole: no contact, cast, overlap or
sweep meets its two triangles, so a cave entrance can open in the
terrain onto a mesh below. A ray exactly on a hole's edge meets the
ground beside it. A height field needs no materials to have
holes: with a count of 0, each cell is 0 or a hole. A cast hit on a
painted mesh or height field reports the group it struck in
`m3CastHit.material`, and any mesh or height field the triangle or cell in
`m3CastHit.element`, for a game with more kinds of ground than eight.

A body may cover any number of triangles of a mesh or a height field: all
of them count, and four points around the body carry it. Each costs time,
though, about a third of a microsecond a step on a desktop, so ground cut
much finer than the bodies on it is better cut coarser for collision.

A body meets one mesh, height field or voxel chunk in up to four directions
at once: in a groove both sides hold it, and on uneven ground a crate leans on
a step and on the floor beside it. Contacts within 8 degrees of each other
count as one direction. The room for all but the first is
`m3WorldDef.furtherCapacity`; [limits.md](limits.md) says how to size it.

A terrain can be many height fields, on one body or on one each. Where
two fields share border edges, with the same `cellSize` and each border
sample of one on one of the other, within 5 mm, the ground goes on: a
body slides, rolls and drives over the seam as inside one field, and a
ridge along it collides as one there would. In a valley along a seam each
field holds a body with a normal of its own, where one field keeps the
deeper one, so a path there is close to one field's but not the same. The
fields need no setup and can be turned against each other, so rows of
chunks that share their border samples are enough. A field with other
cells than its neighbor's, such as a coarser level of detail, still
collides, but its border stays a rim that a sliding body can catch on. So does the border beside a hole, or beside a field that the body
does not collide with.

A floor can be many shapes side by side: boxes, hulls, voxel chunks,
meshes and height fields, on one body or on several, and a lift or a bridge
beside it. Balls, capsules, boxes and hulls roll and slide over the seams as
over one box, as long as the ground is flat there and level within 5 mm. For
something very small it is less: half the radius of a ball or a capsule, and
half the height of a thin plate. A higher ledge is a step and can catch them.
The ground under a body's middle
carries it. The edge of the one beside it shows up among the contacts with
no impulse, so a belt or a lift pulls a body along only once it stands on
it.

## Forces and impulses

- `m3Body_ApplyForce`, `m3Body_ApplyTorque` and
  `m3Body_ApplyForceAtPoint` add to what the next step applies,
  beside gravity, over every substep; the step then clears them. They
  are part of a snapshot, so a snapshot taken between a force and its
  step replays the same motion.
- `m3Body_ApplyForceKeepAsleep` is for a force that acts in every step, as
  a wind, a conveyor or a magnet: it wakes nothing and keeps nothing awake.
  An awake body takes it as it takes `m3Body_ApplyForce`, and falls asleep
  once it rests. A sleeping body takes nothing, so wake it with
  `m3Body_SetAwake` when the force becomes strong enough to move it.
- `m3Body_ApplyLinearImpulse`, `m3Body_ApplyAngularImpulse` and
  `m3Body_ApplyLinearImpulseAtPoint` change the velocity at once.
- `m3Body_SetLinearVelocity` and `m3Body_SetAngularVelocity` set it.

A point is given in world space; the arm runs from the centre of mass.
Only dynamic bodies take forces and impulses, and anything that is not
zero wakes the body, except through `m3Body_ApplyForceKeepAsleep`. A disabled body takes no force or torque, since the
step does not move it, and a body that stops moving before the step,
turned static or kinematic, put to sleep or disabled, drops the force
and torque it held. An impulse whose result would pass 1e5 m/s or
rad/s is refused.

## Wind

`m3World_SetWindDrag` lets the world's wind (`m3World_SetWind`) push
rigid bodies. While it blows, each awake dynamic body's velocity is drawn
toward the wind's at a rate of the drag times the body's area over its
mass: a crate of cardboard drifts sooner than one of lead. A body's area
is its shapes' volume over twice its reach from its centre, two thirds
of a ball's disk, whatever way it faces. The wind wakes no sleeping body,
since it gusts. A drag of 0, the default, leaves rigid bodies alone.

## Moving bodies by hand

- `m3Body_SetTransform` teleports a body: the pose lands at once,
  velocities stay, and bodies around both the old and the new place
  wake. A static body wakes every sleeping body its shapes overlap at
  either place.
- `m3Body_SetTargetTransform` drives a kinematic body to a pose: the
  next step gives it the velocities that land it exactly there, then
  the target clears. It is how to move elevators, doors and platforms.
  A target more than 1e6 m away is refused with `m3_errorLimit`.
- `m3Body_SetType` turns a body static, kinematic or dynamic. Turning
  dynamic rebuilds its mass from its shapes, turning static zeroes its
  velocities, and the bodies around it wake, every sleeping body its
  shapes overlap included when it turns static. A body with a plane,
  mesh, height field or voxel chunk stays static.
- `m3Body_Enable` with false takes a body out of the simulation and
  out of every query without destroying it. Enabling or disabling a
  static body wakes every sleeping body its shapes overlap.
- `m3Body_SetMotionLocks` holds any of the six axes still, for 2.5D
  games and upright enemies.

## Sleep

A body at rest falls asleep and costs next to nothing until something
wakes it ([determinism](determinism.md#the-step)). `m3Body_EnableSleep`
keeps one body awake, `m3Body_SetSleepThreshold` changes its resting
speed, and `m3Body_SetAwake` wakes it or puts it to sleep at once with
its velocities zeroed. Only a dynamic body sleeps: a static or kinematic
body is always awake, and `m3Body_SetAwake` refuses it.

A body or a shape that is destroyed wakes every sleeping body it
overlaps, and a car parked on it, so nothing stays in the air.

A game that streams its ground out and wants to find what lies on it where
it was destroys the ground with `m3DestroyBodyKeepAsleep` or
`m3DestroyShapeKeepAsleep`, which wake nothing. The bodies then sleep over
nothing. One that is touched, pushed or set falls, and takes the ones it
touches along, so keep what moves away from there. When the ground is
created again it wakes every body it overlaps, and they come to rest on it
as before.

## Stacks

Boxes and hulls stand on each other and stay: a column of 20 boxes of 1
m or of 10 boxes of 10 cm stands by itself, whether it may sleep or
not. Two hulls that hardly move keep their contact from step to step,
as does one on a plane, so a column does not lean over by a little more
in each.

Two hulls, or a hull and a plane, that come together fast get their
contact in the step in which they meet, as a whole, if they come no
further than 25 cm in it, which is 15 m/s at 60 steps a second. So a
crate that falls flat on another or on a plane stays within a few
millimeters of where it fell, and one that comes down on an edge tips
over it. On a mesh, a height field or voxels, and for the other shapes,
the contact is made when the two are 2 cm apart or overlap: on a mesh a
crate of half a meter slid 6 mm on average and 3 cm at most. One that
comes down fast and a little tilted is still thrown over there: at 20
m/s and 2 degrees it fell over in 18 of 60 falls on a mesh and in one on
a box. A lift or a piston that `m3Body_SetTargetTransform` drives is met
by the way it goes in that step, from rest as well. What turns, such as
a door on its hinge, may be met one step later.

A fast crate that lands is told in the step in which it meets the other,
where up to release 1.14 it could be told one step later. If a third body
turns it away in that same step, its begin event still comes, and its end
event in the next step.

A contact is a stiff spring, and each box sinks into the one below it
by what lies on it. The sink is a length, the same for a crate and for
a die, so small boxes and tall columns are the ones that still fall at
the default settings: ten dice of 1 cm do, and so do 20 boxes of 10 cm
and 40 of 1 m. If a game needs such a stack, make the contacts stiffer
**and** take more substeps:

```c
m3World_SetContactTuning(world, 60.0f, 10.0f, 3.0f); // twice the default 30 Hz
(void)m3World_Step(world, 1.0f / 60.0f, 8);          // and twice the 4 substeps
```

With these, 40 boxes of 1 m stand, 30 of 10 cm, 20 dice of 2 cm and 15
of 1 cm. Raise the two together, one substep for each 7.5 Hz: more
substeps alone leave the sink as it is, and a stiffer contact alone
shakes. A step then takes longer, and the results are others, so choose
before a game records any.

## Materials

Each shape has a `friction` (default 0.6), a `restitution` (default 0),
a `rollingResistance` (default 0) and a `density` (default 1 kg/m3),
and the setters change them while the game runs; `m3Shape_SetDensity`
rebuilds the body's mass. A contact reads its shapes' materials when the
step prepares it, so a change applies from the next step, and a
sleeping stack keeps its old values until something wakes it.

Rolling resistance brakes rolling at contacts, the larger of the two
shapes' values, scaled by the pair's size. Without it a sphere rolls
forever, and the bodies it touches never sleep; 0.01 to 0.1 feels like
soft ground. A shape's `surfaceVelocity` makes it a conveyor: contacts
drive the speed along the surface toward it, so crates ride a belt at
the belt's speed, and a belt on a dynamic deck pushes the deck back.

## Collision filters

Each shape has `categoryBits` (default 1), `maskBits` (default all bits)
and `groupIndex` (default 0). Two shapes collide when each one's
category shares a bit with the other's mask. A shared non-zero group
overrides that: positive always collides, negative never does.
`m3Shape_SetFilter` changes the three while the game runs, and wakes
the shape's body, or every sleeping body a static shape overlaps. Every ray,
cast and overlap takes an `m3QueryFilter` the same way;
`m3DefaultQueryFilter` sees everything.

A **sensor** shape, `isSensor` in its def, detects overlap and fires
its own begin and end events, but never pushes: bodies pass through it,
it stops nothing, and it wakes nothing. Sensors do not sense other
sensors.

## Continuous collision

A fast dynamic body sweeps against static geometry each step, so it
cannot pass through a thin wall or a floor between steps. The middle of
each of its shapes also stays in front of static ground while it lands,
slides and tumbles there, so a coin or a shell casing does not sink
through a height field or a mesh, which have no inside to push it out
of. The sweep stops a body that flies into something, and not one that
rolls or slides along the ground, so a fast ball gets as far as its
velocity says over the triangles of a mesh or the cells of a height
field. A ledge it can still catch on. A contact the
pre-solve callback refuses lets it pass. A body with `enableBullet` also
sweeps against dynamic and kinematic bodies, however fast either of the
two is.

When what a bullet meets moves too, the two go on together along the
other's way, so that they still touch when the next step looks for their
contact, which changes their velocities. With a kinematic body the bullet
goes all the way. With a dynamic one they go as far as its momentum takes
both: a truck carries a pebble along, and a pebble that hits a truck waits
at it. What holds the bullet holds it on that way too:

| What holds it | What the bullet does |
|---|---|
| Something ahead on that way | Stops at it, and a dynamic body it goes with stops too. |
| A contact with the ground, a crate, a lift or another bullet | Goes along it, not into it, and does not turn. A lift takes it along, and what falls on it does not press it through the lift. |
| A lock against an axis | Moves only along the free ones. |
| A sensor, a filtered pair, a joint that only filters | Goes on: these hold nothing. |

A dynamic body on a joint of its own takes along a bullet no heavier than
itself, and goes on past a heavier one.

Some things still get past a bullet: another bullet, a kinematic body that
goes on through a wall that holds it, a body that turns more than about 20
degrees in a step, one that a wall stops in the same step, anything while it
sleeps, and whatever flies at a bullet on a joint or with an anchor of a
soft body, which is swept only while it is fast itself and not taken along:
a fast body can go right through it. And some still go into each other:

- What closely follows a body that waits at a bullet, for that step.
- A second body that reaches the bullet in the same step, from any side.
  The first one it meets counts. The other can run into it, or it into the
  other, by what that one still moves in the step: at 30 m/s and 60 steps
  a second up to half a meter, even past a thin one. Shorter steps make it
  less.
- A bullet and a soft body. The sweep does not see its particles, so a
  bullet that lies on a trampoline can be carried through it.
- A pair that the pre-solve callback refuses: it is asked once they touch.

`m3World_EnableContinuous` turns the whole pass, on by default, off or on.

## World settings

The world def sets these at creation, and each setter changes one while
the game runs:

| Setter | Default | Meaning |
|---|---|---|
| `m3World_SetGravity` | (0, -10, 0) | Sleeping bodies stay asleep until something wakes them. |
| `m3World_SetContactTuning` | 30 Hz, damping ratio 10, 3 m/s | How stiff contacts are, and how fast an overlap is pushed apart. Contacts with static bodies run at twice the frequency. |
| `m3World_SetRestitutionThreshold` | 1 m/s | Impacts slower than this do not bounce. |
| `m3World_SetMaximumLinearSpeed` | 400 m/s | A hard cap on every dynamic body, every substep. |
| `m3World_SetMaximumAngularSpeed` | 800 rad/s | The same for spin; a body with fast rotation enabled may exceed it, up to 1e5 rad/s. |
| `m3World_EnableSleep` | on | Off wakes every body. |
| `m3World_EnableContinuous` | on | The continuous pass above. |

The speed caps guard against a scene that blows up; they sit far above
anything a working scene reaches. Before them, the step adds the
increment of each force and torque, the host's and the water's, to the
velocities exactly as computed. Only an increment whose sum
would leave float range is held to `M3_SPEED_LIMIT` along its
direction, so a velocity the damping or the caps then read is always
finite, and every step whose arithmetic stays finite keeps its result. Wheels and other legal fast spinners
get `m3Body_EnableFastRotation`. Settings are world state: the journal
records them, a snapshot carries them, and the hash takes them in when
they differ from their defaults.

The broad-phase tree grows lopsided as shapes are added, removed and
moved, which slows queries and the search for pairs. A step rebuilds it
as a balanced tree once as many shapes have changed as it holds, so a
level built one shape at a time is rebuilt on its first step, and a
world at rest never pays for it. `m3World_RebuildBroadphase` rebuilds it
at once, for queries before the first step. Neither changes a result:
the tree is not part of the hash, and pairs, hits and overlaps come in
a fixed order whatever its shape.
