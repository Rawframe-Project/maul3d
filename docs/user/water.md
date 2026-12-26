# Water volumes

A water volume is a box of still or flowing water anchored in the
world. Bodies and soft particles inside it float, slow down and drift
with the current. There is no fluid simulation: the surface is the
box's top face, and the water itself never moves.

## Creating a volume

```c
m3WaterVolumeDef def = m3DefaultWaterVolumeDef();
def.bounds.lowerBound = (m3Pos3){-10.0, -5.0, -10.0};
def.bounds.upperBound = (m3Pos3){10.0, 0.0, 10.0}; // the surface is y = 0
def.flow = (m3Vec3){1.5f, 0.0f, 0.0f};             // a current along x
m3WaterVolumeId pool;
m3Result result = m3CreateWaterVolume(world, &def, &pool);
```

The defaults are the unit box at the origin, a density of 1000 kg/m3,
a linear drag of 2 per second, an angular drag of 1 per second and no
flow. The fields:

| Field | Meaning | Accepted |
|---|---|---|
| `bounds` | The box, in world coordinates. | upper above lower on every axis, each bound within 1e15 m |
| `density` | kg/m3; 1000 is water. | above 0, at most 1e6 |
| `linearDrag` | The rate, per second, at which a body's velocity is pulled toward the flow. | finite, 0 or more |
| `angularDrag` | The rate, per second, at which a body's spin is damped. | finite, 0 or more |
| `flow` | The current's velocity, in the world frame. | each component within 1e5 m/s |

A def that did not come from `m3DefaultWaterVolumeDef`, an empty or
inverted box, a NaN, a density that is not positive, or a drag that is
negative or not finite is refused with `m3_errorInvalid`. A bound, a
density or a flow past its limit, infinities included, is refused with
`m3_errorLimit`. A world holds at most `M3_MAX_WATER_VOLUMES` (8)
volumes, and a ninth is refused with `m3_errorCapacity`.
`m3DestroyWaterVolume` removes one, and `m3WaterVolume_IsValid` says
whether an id still names a live volume.

## What a body feels

Each substep, every shape of a dynamic body is measured against every
live volume by its bounding box: the box the broad phase keeps for it,
a little larger than the shape (in release 1.0.0, 2 cm on every side,
and 10 cm for a native height field). The part of that box inside the water gives:

- **Buoyancy**: a force against gravity of the submerged volume times
  the water's density, applied at the centre of the submerged part.
  A box half under water feels half its full lift, and a body that
  dips one end feels a torque that turns it.
- **Drag**: the water's linear and angular drag, each weighted by the
  fraction of the shape's box under water.
- **Flow**: the current, weighted the same way. Over several shapes
  and volumes, the flows are averaged by their submerged fractions.

Every substep asks where the body is by then, so a body that falls into
water without drag comes back to the height it fell from, and no higher.
Up to release 1.14 the lift was held for a whole step and gave the body
energy: with little drag a light one jumped higher each time.

The step adds the buoyant force and torque to the body's velocity,
then pulls the velocity toward the flow and damps the spin, both
implicitly, so a strong drag settles a body on the current and never
pushes it past. The body's own damping and the speed caps apply after.
The forces themselves are not limited: a huge dense body in dense water
feels its full buoyancy. Only a velocity or spin increment past float
range, which a long thin rod under several dense volumes can reach, is
held to `M3_SPEED_LIMIT` along its direction, as for every force (see
[the speed caps](bodies-and-shapes.md#world-settings)). The drag and
damping then multiply a finite velocity.

The model reads bounding boxes, not shapes: a sphere floats like its
box, a long body turned diagonally holds more water than its volume,
and a small body rides a little high, since its margin is a larger
part of its box. It is approximate on purpose, and deterministic like every
other result. Static and kinematic bodies feel nothing, and an
infinite plane never floats.

## Water a game makes itself

A volume has a flat top, one current and a place among eight. For waves, a
river or a whole sea, the game keeps the water and asks
`m3Shape_GetSubmergedPart` how much of a shape lies below a plane. The
answer is measured on the shape itself, not on its bounds: the volume
below, its center, the volume of the whole and the area the surface cuts
out. The game pushes the body with it:

```c
// The game's own sea: the height of a wave at a point, and the way its
// surface faces there.
static m3Pos3 WaveAt(m3Pos3 at, float time, m3Vec3* upOut)
{
    const float height = 0.25f; // meters, up and down from y = 0
    const float turn = 0.4f;    // radians a meter: waves of 16 m
    m3CosSin wave = m3ComputeCosSin(turn * (float)at.x - 1.5f * time);
    *upOut = (m3Vec3){-height * turn * wave.c, 1.0f, 0.0f};
    return (m3Pos3){at.x, (double)(height * wave.s), at.z};
}

// Pushes a body of one shape with that sea. Called before each step.
static void FloatBody(m3World* world, m3BodyId body, m3ShapeId shape, float time, float dt)
{
    m3Vec3 up;
    m3Pos3 surface = WaveAt(m3Body_GetPosition(world, body), time, &up);
    m3SubmergedPart part;
    if (m3Shape_GetSubmergedPart(world, shape, surface, up, NULL, &part) != m3_success)
    {
        return;
    }
    float wet = part.wholeVolume > 0.0f ? part.volume / part.wholeVolume : 0.0f;
    m3Body_SetAngularDamping(world, body, 1.0f * wet); // slows the spin
    if (part.volume > 0.0f)
    {
        // The lift: the weight of the water that would be there.
        m3Vec3 lift = m3MulSV3(-1000.0f * part.volume, m3World_GetGravity(world));
        m3Body_ApplyForceAtPoint(world, body, lift, part.center);
        // The drag toward the current, against the velocity after the step.
        m3Vec3 current = {0.5f, 0.0f, 0.0f};
        m3Vec3 v = m3Body_GetLinearVelocity(world, body);
        float rate = 2.0f * wet;
        float k = m3Body_GetMass(world, body) * rate / (1.0f + rate * dt);
        m3Vec3 drag = {k * (current.x - v.x), k * (current.y - v.y), k * (current.z - v.z)};
        m3Body_ApplyForce(world, body, drag);
    }
}
```

- **The drag** is taken against the velocity the body will have after the
  step, `v / (1 + rate * dt)`. The plain `v - v * rate * dt` turns a body
  back once `rate * dt` passes 1.
- **The area** says how much the lift grows when the body sinks by a meter:
  density times gravity times area, in newtons a meter. A float bobs at
  the root of that over its mass, in radians a second, and is damped well
  against it.
- **Sleep.** Every force wakes a body, so one that is pushed before each
  step never falls asleep. Leave out a body that lies on the ground below
  the water and has come to rest, and wake it with `m3Body_SetAwake` when
  the water around it changes.
- **A body of several shapes** asks for each of them and is pushed by each.
- A sphere, a capsule, a box and another hull can be asked. A dry shape
  answers a volume of 0 and the center of the whole, so the answer can be
  used without a check for zero, but not divided by its volume.

One plane is good for a body up to a quarter of the wavelength. A longer
one feels too much of a wave: over a wave of its own length, a boat of
10 m pitches twice as hard as it should. Ask for it in slices of at most a
fifth of the wavelength, each with the plane over its middle:

```c
// The lift on a long hull in slices along its keel. Called before each step.
static void FloatBoat(m3World* world, m3BodyId body, m3ShapeId hull, float length, float time)
{
    enum
    {
        SLICES = 4
    };
    m3Slab slab;
    slab.origin = m3Body_GetPosition(world, body);
    slab.axis = m3Body_GetWorldVector(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    for (int32_t i = 0; i < SLICES; ++i)
    {
        slab.low = length * ((float)i / (float)SLICES - 0.5f);
        slab.high = length * ((float)(i + 1) / (float)SLICES - 0.5f);
        float middle = 0.5f * (slab.low + slab.high);
        m3Pos3 over = slab.origin;
        over.x += (double)(middle * slab.axis.x);
        over.y += (double)(middle * slab.axis.y);
        over.z += (double)(middle * slab.axis.z);
        m3Vec3 up;
        m3Pos3 surface = WaveAt(over, time, &up);
        m3SubmergedPart part;
        if (m3Shape_GetSubmergedPart(world, hull, surface, up, &slab, &part) == m3_success &&
            part.volume > 0.0f)
        {
            m3Vec3 lift = m3MulSV3(-1000.0f * part.volume, m3World_GetGravity(world));
            m3Body_ApplyForceAtPoint(world, body, lift, part.center);
        }
    }
}
```

The slices share their planes, so nothing is counted twice or left out. A
slab goes with boxes and hulls. The question changes nothing in the world
and is not recorded by the journal; the forces are, so a replay pushes the
bodies as the game did.

## What a soft particle feels

A soft body particle inside a volume, edges included, trades gravity
for buoyancy as if the particle had a density of 1000: in water of
density 1000 it hangs still, denser water lifts it and thinner water
lets it sink. Its velocity is pulled toward the flow by the volume's
linear drag, as a body's is. Where volumes overlap, the one created in
the lowest slot acts on the particle alone.

## Waking and determinism

Creating or destroying a volume wakes every dynamic body whose bounds
touch its box: a sleeper floats when the water arrives and falls when
it leaves. Creating and destroying volumes is recorded by the journal
and replayed like any other call, and a snapshot carries every volume.

The world hash takes in the volumes only while one is alive, so a
world that never had water hashes as before, while destroying a
volume and creating it again changes the hash.
