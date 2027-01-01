# Joints

A joint constrains how two bodies move against each other. Each type
has its own def, from its own `m3Default...JointDef`, and its own
create; a def of another type is refused. Anchors and axes are given in
each body's frame. By default the two bodies of a joint do not collide
with each other; `enableConnectedCollision` lets them.

A joint rests while one of its bodies is disabled with `m3Body_Enable`: it
neither pushes nor breaks, and what hung on it falls. Once both bodies are
enabled it works again, from no stored impulse. A joint with no dynamic body
at either end has nothing to hold either, and lets its load go.

A joint gives a little under its load, as a spring of 60 Hz does, or of a
quarter of the substeps' rate where that is less. Twelve links of 1 m that
hang are 1 cm longer than they are at 240 substeps a second, 4 cm at 120 and
16 cm at 60.

## A door on a hinge

```c
m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
// The door frame is a static body at the origin, the door a dynamic
// body 0.5 m along x; the hinge is given in each body's frame.
def.bodyIdA = frame;
def.bodyIdB = door;
def.localAnchorA = (m3Vec3){0.0f, 1.1f, 0.0f};
def.localAnchorB = (m3Vec3){-0.5f, 0.0f, 0.0f};
def.localAxisA = (m3Vec3){0.0f, 1.0f, 0.0f}; // a vertical hinge
def.localAxisB = (m3Vec3){0.0f, 1.0f, 0.0f};
def.enableMotor = true;
def.motorSpeed = 1.0f;       // rad/s
def.maxMotorEffort = 500.0f; // N m
def.enableLimit = true;
def.lowerAngle = 0.0f;
def.upperAngle = 1.5f; // it opens to about 86 degrees
m3JointId hinge;
m3Result result = m3CreateRevoluteJoint(world, &def, &hinge);
```

## The types

| Type | Holds | Parts |
|---|---|---|
| Spherical | Two anchors together, a ball joint. | Twist limit about the A frame's axis, a swing cone around it, a spring toward a target rotation. |
| Revolute | One rotation axis, a hinge. Its angle is zero at equal rotations if both bodies name the same local axis, else where the two axes put it: read it after creation. | Limit, motor, spring toward a target angle. |
| Prismatic | One translation axis, a slider. The turn about it stays what it was when the slider was created. | Limit, motor, spring toward a target translation. |
| Weld | Everything, at the pose the bodies had when it was created. | |
| Distance | The anchors' distance within `[minLength, maxLength]`: a rod when the two are equal, a rope when they differ. | A spring toward `length`, which the range still bounds. |
| Generic | Each of six axes of the joint frame locked, free or limited, a limit rigid or soft. | One motor on a free or limited axis, and a spring toward a target on each free or limited axis. At most one angular axis may be limited or carry a spring, and the other two must then be both locked or both free. |
| Wheel | Body B slides along a suspension axis of A and spins freely about its own axle. | Suspension limit and spring, a motor on the spin, and steering. |
| Filter | Nothing; it only stops its two bodies colliding. | |
| Parallel | An axis of A parallel to an axis of B; translations and the twist about the axis stay free. | |
| Motor | B driven toward a target pose relative to A, a servo weld. | Force and torque budgets; the spring sets the stiffness. |
| Gear | `spinA + ratio * spinB` constant: a positive ratio counter-rotates, a negative one turns the same way. | Both bodies must be hinged to one common frame. |
| Pulley | A rope from each body over a fixed world point: `length1 + ratio * length2` constant. | The rope is rigid both ways. |

A wheel joint's axle is set exactly perpendicular to its suspension
axis when it is created; one more than slightly skewed is refused. The
wheel joint is the rigid-wheel path for vehicles; the raycast
[vehicles](vehicles.md) are the default.

## Limits, motors and springs

The setters change a joint's parts while the game runs:
`m3Joint_EnableLimit` and `m3Joint_SetLimits`, `m3Joint_EnableMotor`,
`m3Joint_SetMotorSpeed` and `m3Joint_SetMaxMotorEffort`,
`m3Joint_EnableSpring`, `m3Joint_SetSpringHertz` and
`m3Joint_SetSpringDampingRatio`. A motor runs at its speed within its
effort budget, a torque for an angular motor and a force for a linear
one. A spring pulls toward its target with a frequency up to 1e5 Hz and
a damping ratio up to 1e4: `m3RevoluteJoint_SetTargetAngle` (in
[-pi, pi]), `m3Joint_SetTargetTranslation` and
`m3SphericalJoint_SetTargetRotation`, each read back by its `Get`
twin. A setter for a part the joint's
type does not have changes nothing and counts one misuse; a getter for
it returns 0. Changing a part wakes both bodies.

- `m3MotorJoint_SetOffsets` aims a motor joint, and
  `m3MotorJoint_SetMaxForce` and `m3MotorJoint_SetMaxTorque` set its
  budgets, 0 for no cap. A motor joint without a spring holds nothing.
- `m3DistanceJoint_SetLengthRange` and `m3DistanceJoint_SetLength` change
  a distance joint's range and rest length.
- `m3WheelJoint_EnableSteering` and the other `m3WheelJoint_` setters
  steer a wheel joint toward a target angle with a stiffness, a damping
  and a torque budget of their own.
- `m3SphericalJoint_EnableCone` and `m3SphericalJoint_SetConeAngle`
  shape a ball joint's swing.
- The generic joint's springs are set per axis, numbered as its
  `motorAxis` is (0 to 2 linear, 3 to 5 angular):
  `m3GenericJoint_EnableSpring`, `m3GenericJoint_SetSpringHertz`,
  `m3GenericJoint_SetSpringDampingRatio` and `m3GenericJoint_SetTarget`,
  meters along a linear axis or radians in [-pi, pi] about an angular
  one, each read back by its `Get` or `Is` twin. The def's
  `enableLinearSpring`, `linearSpringHertz` and the other spring arrays
  set them at create. A torsion spring is an angular axis left free
  with a spring on it; a springy slider is a free linear axis. A
  locked axis refuses a spring, and a spring on the motor's axis shares
  the motor's budget while the motor is on.
- A generic joint's limit is rigid unless softened.
  `m3GenericJoint_SetLimitSoftness` gives a limited axis a spring for its
  limit, a frequency and a damping ratio: past its bound the axis is
  pushed back as that spring would push, and inside its range it stays
  free. A frequency of 0 makes the limit rigid again. It suits a door
  bumper, a suspension stop or a shoulder that strains past its range.
  `m3GenericJoint_GetLimitHertz` and `m3GenericJoint_GetLimitDampingRatio`
  read the values back, and the def's `linearLimitHertz` and the other
  limit arrays set them at create. An axis that is not limited refuses
  them.

`m3Joint_GetAngle` and `m3Joint_GetTranslation` read a joint's current
angle and slide, the spin and the suspension travel for a wheel joint.

## Breaking

`m3Joint_SetBreakLimits` gives a joint a force cap and a torque cap.
When either reaction at the end of a step passes its cap, the joint
destroys itself inside that step, and `m3World_GetJointEvents` reports
it. Because the break happens in the step, it replays and rolls back
like everything else. A cap of 0 is no cap; both 0, the default, make
a joint unbreakable. `m3Joint_GetReactionForce` and
`m3Joint_GetReactionTorque` read the size of the last step's reaction,
and read 0 until the first step after a restore.

## The lever limit

A joint holding a heavy body by a long arm, or a light one by a short
arm against a heavy one, can ask more of the solver than float
arithmetic can give. Creates and changes that would carry a joint past
`M3_JOINT_LEVER_LIMIT` are refused with `m3_errorLimit`, which counts
no misuse since the bodies' masses decide it; [the magnitude
limits](limits.md#magnitude-limits) explain the ratio.

## Ropes and worker threads

A body feels its joints in the order they were created, on any number
of threads, as long as none was destroyed: a new joint takes the place
of a destroyed one. So a rope whose links are created one after another
is solved one after another, and a step gains nothing from worker
threads for it. Create every other joint first and then the rest, and
nearly all of them can be solved at once: a rope of 1,000 links then
takes about 40 % less time on eight threads, and holds as well. The
order is part of the results, so create and destroy joints in the same
order on every machine.

## The joint's life

`m3DestroyJoint` removes a joint, and destroying either body removes
it too. `m3Joint_GetType`, `m3Joint_GetBodyA`, `m3Joint_GetBodyB`,
`m3Joint_GetLocalAnchors` and `m3Joint_GetLocalFrames` read a joint
back, `m3PulleyJoint_GetGroundAnchors` a pulley's world points, and
`m3Body_GetJoints` lists a body's joints.
Creating, changing and destroying joints are journal operations, and a
joint's settings and stored impulses are part of a snapshot and the
world hash.
