// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Restore's magnitude checks at their edges (src/snapshot_bounds.c). A
// scene holding every record kind is snapshotted; then, one value at a
// time, the snapshot with that value at its limit must restore, and the
// one with the next value past it must be refused with the world left as
// it was.

#include "helpers.h"
#include "joint.h"
#include "joint_solver.h"
#include "snapshot_bounds.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    // The snapshot header ahead of the fixed prefix.
    HEADER_BYTES = M3_SNAPSHOT_HEADER_BYTES
};

// The live slots the cases write into.
typedef struct Scene
{
    m3World* world;
    int32_t ball;    // a dynamic body with one sphere
    int32_t hinge;   // a revolute joint with a motor
    int32_t gear;    // a gear joint
    int32_t pulley;  // a pulley joint
    int32_t servo;   // a motor joint
    int32_t wheel;   // a wheel joint
    int32_t hero;    // a character, on a kinematic body
    int32_t vehicle; // a vehicle with a drivetrain
    int32_t soft;    // a closed lattice with an anchor
    int32_t pool;    // a water volume
    int32_t rail;    // a kinematic body with a box
    int32_t dot;     // a soft body of one particle
    int32_t jelly;   // a soft body of one tet
    int32_t six;     // a generic joint with a limited axis
    int32_t cone;    // a spherical joint with a cone
    int32_t bare;    // a spherical joint with its cone off
    int32_t rope;    // a distance joint with a range of 1 to 2 m
} Scene;

typedef enum Which
{
    which_world,
    which_ball,
    which_ballShape,
    which_heroBody,
    which_hinge,
    which_gear,
    which_pulley,
    which_servo,
    which_wheel,
    which_hero,
    which_vehicle,
    which_firstWheel,
    which_firstGear,
    which_soft,
    which_particle, // the lattice's second particle; the first is anchored
    which_anchor,
    which_pool,
    which_rail,
    which_edge, // the lattice's first edge
    which_jelly,
    which_tet, // the tet body's tet
    which_six,
    which_dot,
    which_cone,
    which_bare,
    which_rope,
} Which;

static int32_t SlotOf(const Scene* s, Which which)
{
    const m3World* w = s->world;
    switch (which)
    {
    case which_world:
        return 0;
    case which_ball:
        return s->ball;
    case which_ballShape:
        return w->bodies.bodyShapeHead[s->ball];
    case which_heroBody:
        return w->characters.charBody[s->hero];
    case which_hinge:
        return s->hinge;
    case which_gear:
        return s->gear;
    case which_pulley:
        return s->pulley;
    case which_servo:
        return s->servo;
    case which_wheel:
        return s->wheel;
    case which_hero:
        return s->hero;
    case which_vehicle:
        return s->vehicle;
    case which_firstWheel:
        return s->vehicle * M3_MAX_VEHICLE_WHEELS;
    case which_firstGear:
        return s->vehicle * M3_MAX_DRIVETRAIN_GEARS;
    case which_soft:
        return s->soft;
    case which_particle:
        return s->soft * M3_MAX_SOFTBODY_PARTICLES + 1;
    case which_anchor:
        return s->soft * M3_MAX_SOFTBODY_ANCHORS;
    case which_pool:
        return s->pool;
    case which_rail:
        return s->rail;
    case which_edge:
        return s->soft * M3_MAX_SOFTBODY_EDGES;
    case which_jelly:
        return s->jelly;
    case which_tet:
        return s->jelly * M3_MAX_SOFTBODY_TETS;
    case which_six:
        return s->six;
    case which_dot:
        return s->dot;
    case which_cone:
        return s->cone;
    case which_bare:
        return s->bare;
    case which_rope:
        return s->rope;
    }
    return 0;
}

// Where byte `at` of element `which` of the field at offset sits in a
// snapshot of the scene's world.
static uint8_t* At(const Scene* s, uint8_t* snap, size_t field, size_t width, Which which,
                   size_t at)
{
    int64_t offset = m3StateFieldAt(s->world, field);
    CHECK(offset >= 0, "the field is snapshot state");
    return snap + HEADER_BYTES + (offset < 0 ? 0 : offset) + width * (size_t)SlotOf(s, which) + at;
}

static void PutF32(uint8_t* at, float value)
{
    memcpy(at, &value, sizeof(value));
}

static void PutF64(uint8_t* at, double value)
{
    memcpy(at, &value, sizeof(value));
}

// One float, or one double for a position, written over the snapshot.
typedef struct Value
{
    size_t field;
    size_t width; // the element's size
    Which which;
    size_t at; // the byte within the element
    bool wide; // a double
} Value;

#define F(name)                     offsetof(m3World, name)
#define SCALAR(name, w)             {F(name), sizeof(float), (w), 0, false}
#define COMPONENT(name, type, w, c) {F(name), sizeof(type), (w), sizeof(float) * (size_t)(c), false}
#define POSITION(name, type, w, at) {F(name), sizeof(type), (w), (at), true}

typedef struct Case
{
    const char* name;
    Value value;
    double limit; // restores
    int toward;   // +1 when the values past the limit lie above it, -1 below
} Case;

// The next value past the limit, in the value's own precision.
static double Past(const Case* k)
{
    if (k->value.wide)
    {
        return nextafter(k->limit, k->limit + (double)k->toward * (fabs(k->limit) + 1.0));
    }
    float limit = (float)k->limit;
    return (double)nextafterf(limit, limit + (float)k->toward * (fabsf(limit) + 1.0f));
}

// clang-format off
static const Case s_cases[] = {
    // The world.
    {"gravity", COMPONENT(gravity, m3Vec3, which_world, 1), (double)(-M3_ACCEL_LIMIT), -1},
    {"contact hertz", SCALAR(contactHertz, which_world), (double)(M3_HERTZ_LIMIT), +1},
    {"contact damping", SCALAR(contactDampingRatio, which_world), (double)(M3_RATIO_LIMIT), +1},
    {"push speed", SCALAR(contactPushMaxSpeed, which_world), (double)(M3_SPEED_LIMIT), +1},
    {"restitution threshold", SCALAR(restitutionThreshold, which_world), (double)(0.0), -1},
    {"linear speed cap", SCALAR(maximumLinearSpeed, which_world), (double)(M3_SPEED_LIMIT), +1},
    {"angular speed cap", SCALAR(maximumAngularSpeed, which_world), (double)(M3_SPEED_LIMIT), +1},
    {"hit threshold", SCALAR(hitEventThreshold, which_world), (double)(0.0), -1},
    {"wind speed", SCALAR(windSpeed, which_world), (double)(M3_SPEED_LIMIT), +1},
    {"gust hertz", SCALAR(windGustHertz, which_world), (double)(M3_HERTZ_LIMIT), +1},
    {"gust scale", SCALAR(windGustScale, which_world), (double)(M3_RATIO_LIMIT), +1},
    {"gust phase", SCALAR(windPhase, which_world), (double)(4.0f * M3_PI), +1},
    // Bodies.
    {"dynamic velocity", COMPONENT(bodies.linearVelocities, m3Vec3, which_ball, 0), (double)(M3_SPEED_LIMIT), +1},
    {"kinematic velocity", COMPONENT(bodies.linearVelocities, m3Vec3, which_heroBody, 0), (double)(M3_KINEMATIC_SPEED_LIMIT), +1},
    {"spin", COMPONENT(bodies.angularVelocities, m3Vec3, which_ball, 2), (double)(-M3_SPEED_LIMIT), -1},
    {"gravity scale", SCALAR(bodies.gravityScales, which_ball), (double)(M3_RATIO_LIMIT), +1},
    {"linear damping", SCALAR(bodies.linearDamping, which_ball), (double)(0.0), -1},
    {"angular damping", SCALAR(bodies.angularDamping, which_ball), (double)(0.0), -1},
    {"held force", COMPONENT(bodies.bodyForce, m3Vec3, which_ball, 1), (double)(M3_FORCE_LIMIT), +1},
    {"held torque", COMPONENT(bodies.bodyTorque, m3Vec3, which_ball, 0), (double)(-M3_FORCE_LIMIT), -1},
    {"sleep threshold positive", SCALAR(bodies.bodySleepThreshold, which_ball), (double)FLT_TRUE_MIN, -1},
    {"sleep time", SCALAR(bodies.sleepTimes, which_ball), (double)(0.0), -1},
    {"way at rest", COMPONENT(bodies.stillMoves, m3Vec3, which_ball, 0), (double)(0.1f * 0.05f), +1},
    {"turn at rest", COMPONENT(bodies.stillTurns, m3Vec3, which_ball, 2), (double)(-0.1f * 0.05f), -1},
    // Shapes.
    {"density", SCALAR(shapes.shapeDensity, which_ballShape), (double)(M3_DENSITY_LIMIT), +1},
    {"friction", SCALAR(shapes.shapeFriction, which_ballShape), (double)(0.0), -1},
    {"restitution", SCALAR(shapes.shapeRestitution, which_ballShape), (double)(M3_RATIO_LIMIT), +1},
    {"rolling resistance", SCALAR(shapes.shapeRollingResistance, which_ballShape), (double)(0.0), -1},
    {"surface velocity", COMPONENT(shapes.shapeSurfaceVel, m3Vec3, which_ballShape, 0), (double)(M3_SPEED_LIMIT), +1},
    {"shape offset", COMPONENT(shapes.shapeLocalPos, m3Vec3, which_ballShape, 1), (double)(M3_LOCAL_LIMIT), +1},
    // Joints.
    {"anchor A", COMPONENT(joints.jointLocalA, m3Vec3, which_hinge, 0), (double)(M3_LOCAL_LIMIT), +1},
    {"anchor B", COMPONENT(joints.jointLocalB, m3Vec3, which_hinge, 2), (double)(-M3_LOCAL_LIMIT), -1},
    {"break force", COMPONENT(joints.jointBreak, m3Vec3, which_hinge, 0), (double)(0.0), -1},
    {"break torque", COMPONENT(joints.jointBreak, m3Vec3, which_hinge, 1), (double)(0.0), -1},
    {"motor speed", COMPONENT(joints.jointMotor, m3Vec3, which_hinge, 0), (double)(M3_SPEED_LIMIT), +1},
    {"motor effort", COMPONENT(joints.jointMotor, m3Vec3, which_hinge, 1), (double)(M3_FORCE_LIMIT), +1},
    {"unused motor slot", COMPONENT(joints.jointMotor, m3Vec3, which_hinge, 2), (double)(0.0), +1},
    {"unused motor slot below", COMPONENT(joints.jointMotor, m3Vec3, which_cone, 2), (double)(0.0), -1},
    {"spring hertz", COMPONENT(joints.jointSpring, m3Vec3, which_hinge, 0), (double)(M3_HERTZ_LIMIT), +1},
    {"gear ratio", COMPONENT(joints.jointMotor, m3Vec3, which_gear, 2), (double)(M3_RATIO_LIMIT), +1},
    {"gear ratio not zero", COMPONENT(joints.jointMotor, m3Vec3, which_gear, 2), (double)FLT_TRUE_MIN, -1},
    {"gear spin A", COMPONENT(joints.jointMotor, m3Vec3, which_gear, 0), (double)(M3_PI), +1},
    {"gear spin B", COMPONENT(joints.jointMotor, m3Vec3, which_gear, 1), (double)(-M3_PI), -1},
    {"pulley ratio", COMPONENT(joints.jointMotor, m3Vec3, which_pulley, 2), (double)(M3_RATIO_LIMIT), +1},
    {"pulley ratio positive", COMPONENT(joints.jointMotor, m3Vec3, which_pulley, 2), (double)FLT_TRUE_MIN, -1},
    {"pulley ground A", POSITION(joints.jointGroundA, m3Pos3, which_pulley, 0), (double)(M3_POSITION_LIMIT), +1},
    {"pulley ground B", POSITION(joints.jointGroundB, m3Pos3, which_pulley, 8), (double)(-M3_POSITION_LIMIT), -1},
    {"servo force budget", COMPONENT(joints.jointLimits, m3Vec3, which_servo, 0), (double)(M3_FORCE_LIMIT), +1},
    {"servo torque budget", COMPONENT(joints.jointLimits, m3Vec3, which_servo, 1), (double)(M3_FORCE_LIMIT), +1},
    {"servo aim", COMPONENT(joints.jointMotor, m3Vec3, which_servo, 0), (double)(M3_SERVO_AIM_LIMIT), +1},
    {"servo aim below", COMPONENT(joints.jointMotor, m3Vec3, which_servo, 2), (double)(-M3_SERVO_AIM_LIMIT), -1},
    {"steer target", COMPONENT(joints.jointMotor, m3Vec3, which_wheel, 2), (double)(1.0), +1},
    {"steer hertz", COMPONENT(joints.jointTargetQ, m3Quat, which_wheel, 0), (double)(M3_HERTZ_LIMIT), +1},
    {"steer damping", COMPONENT(joints.jointTargetQ, m3Quat, which_wheel, 1), (double)(M3_RATIO_LIMIT), +1},
    {"steer effort", COMPONENT(joints.jointTargetQ, m3Quat, which_wheel, 2), (double)(M3_FORCE_LIMIT), +1},
    {"revolute target", SCALAR(joints.jointTargetScalar, which_hinge), (double)(M3_PI), +1},
    {"target rotation on a hinge", COMPONENT(joints.jointTargetQ, m3Quat, which_hinge, 3), (double)(1.0), +1},
    {"limit order", COMPONENT(joints.jointLimits, m3Vec3, which_hinge, 1), (double)(-1.0), -1},
    {"cone angle", COMPONENT(joints.jointLimits, m3Vec3, which_cone, 2), (double)(0.0), -1},
    {"cone angle with the cone off", COMPONENT(joints.jointLimits, m3Vec3, which_bare, 2), (double)(0.0), -1},
    {"rope minimum length", COMPONENT(joints.jointLimits, m3Vec3, which_rope, 0), (double)(0.0), -1},
    {"rope length order", COMPONENT(joints.jointLimits, m3Vec3, which_rope, 1), (double)(1.0), -1},
    {"rope rest length", COMPONENT(joints.jointLimits, m3Vec3, which_rope, 2), (double)(0.0), -1},
    {"pulley rope constant", COMPONENT(joints.jointLimits, m3Vec3, which_pulley, 2), (double)(0.0), -1},
    {"target on a gear", SCALAR(joints.jointTargetScalar, which_gear), (double)(0.0), +1},
    {"generic linear range", COMPONENT(joints.jointGenLinUpper, m3Vec3, which_six, 0), (double)(-0.5), -1},
    {"generic angular range", COMPONENT(joints.jointGenAngUpper, m3Vec3, which_six, 1), (double)(-0.25), -1},
    // The slots a joint's type does not use stay as its create left them.
    {"unused break slot", COMPONENT(joints.jointBreak, m3Vec3, which_hinge, 2), (double)(0.0), +1},
    {"unused spring slot", COMPONENT(joints.jointSpring, m3Vec3, which_hinge, 2), (double)(0.0), -1},
    {"cone slot on a hinge", COMPONENT(joints.jointLimits, m3Vec3, which_hinge, 2), (double)(0.0), +1},
    {"limit slot on a gear", COMPONENT(joints.jointLimits, m3Vec3, which_gear, 0), (double)(0.0), -1},
    {"motor slot on a ball", COMPONENT(joints.jointMotor, m3Vec3, which_cone, 0), (double)(0.0), +1},
    {"motor slot on a rope", COMPONENT(joints.jointMotor, m3Vec3, which_rope, 1), (double)(0.0), +1},
    {"motor slot on a pulley", COMPONENT(joints.jointMotor, m3Vec3, which_pulley, 0), (double)(0.0), -1},
    {"ground anchor off a pulley", POSITION(joints.jointGroundA, m3Pos3, which_hinge, 0), (double)(0.0), +1},
    {"generic range off a generic joint", COMPONENT(joints.jointGenLinUpper, m3Vec3, which_hinge, 0), (double)(0.0), +1},
    // The impulses a joint's type has no row for.
    {"turn impulse on a hinge", COMPONENT(joints.jointAngularImpulse, m3Vec3, which_hinge, 0), (double)(0.0), +1},
    {"alignment impulse on a pulley", COMPONENT(joints.jointPerpImpulse, m3Vec3, which_pulley, 0), (double)(0.0), -1},
    // Characters.
    {"character radius", SCALAR(characters.charRadius, which_hero), (double)(M3_LOCAL_LIMIT), +1},
    {"character radius positive", SCALAR(characters.charRadius, which_hero), (double)FLT_TRUE_MIN, -1},
    {"character half height", SCALAR(characters.charHalfHeight, which_hero), (double)(M3_LOCAL_LIMIT), +1},
    {"character mass", SCALAR(characters.charMass, which_hero), (double)(M3_MASS_LIMIT), +1},
    {"character push ratio", SCALAR(characters.charPushMax, which_hero), (double)(M3_RATIO_LIMIT), +1},
    {"slope cosine", SCALAR(characters.charCosSlope, which_hero), (double)(1.0), +1},
    // Vehicles.
    {"steer angle", SCALAR(vehicles.vehMaxSteer, which_vehicle), (double)(0.0), -1},
    {"drive force", SCALAR(vehicles.vehDriveForce, which_vehicle), (double)(M3_FORCE_LIMIT), +1},
    {"brake force", SCALAR(vehicles.vehBrakeForce, which_vehicle), (double)(M3_FORCE_LIMIT), +1},
    {"tire grip", SCALAR(vehicles.vehTireGrip, which_vehicle), (double)(M3_RATIO_LIMIT), +1},
    {"lean gain", SCALAR(vehicles.vehLeanGain, which_vehicle), (double)(M3_RATIO_LIMIT), +1},
    {"throttle", SCALAR(vehicles.vehThrottle, which_vehicle), (double)(1.0), +1},
    {"steering", SCALAR(vehicles.vehSteer, which_vehicle), (double)(-1.0), -1},
    {"brake", SCALAR(vehicles.vehBrake, which_vehicle), (double)(1.0), +1},
    {"left track", SCALAR(vehicles.vehTrackLeft, which_vehicle), (double)(1.0), +1},
    {"right track", SCALAR(vehicles.vehTrackRight, which_vehicle), (double)(-1.0), -1},
    {"wheel radius", SCALAR(vehicles.vehWheelRadius, which_firstWheel), (double)(M3_MIN_WHEEL_RADIUS), -1},
    {"wheel contact speed", SCALAR(vehicles.vehWheelLon, which_firstWheel), (double)(2.0f * M3_KINEMATIC_SPEED_LIMIT), +1},
    {"wheel compression", SCALAR(vehicles.vehWheelCompression, which_firstWheel), (double)(0.4f), +1},
    {"wheel compression floor", SCALAR(vehicles.vehWheelCompression, which_firstWheel), (double)(0.0), -1},
    {"gear ratio", SCALAR(vehicles.vehDtGearRatio, which_firstGear), (double)(M3_RATIO_LIMIT), +1},
    // Soft bodies.
    {"particle radius", SCALAR(softBodies.softRadius, which_soft), (double)(M3_LOCAL_LIMIT), +1},
    {"particle radius positive", SCALAR(softBodies.softRadius, which_soft), (double)FLT_TRUE_MIN, -1},
    {"particle gravity scale", SCALAR(softBodies.softGravityScale, which_soft), (double)(M3_RATIO_LIMIT), +1},
    {"compliance", SCALAR(softBodies.softCompliance, which_soft), (double)(0.0), -1},
    {"bend compliance", SCALAR(softBodies.softBendCompliance, which_soft), (double)(0.0), -1},
    {"shape deviation", SCALAR(softBodies.softMaxDeviation, which_soft), (double)(0.0), -1},
    {"pressure", SCALAR(softBodies.softPressure, which_soft), (double)(M3_SOFTBODY_PRESSURE_LIMIT), +1},
    {"pressure floor", SCALAR(softBodies.softPressure, which_soft), (double)(0.0), -1},
    {"pressure on a lone particle", SCALAR(softBodies.softPressure, which_dot), (double)(0.0), +1},
    {"particle mass floor", SCALAR(softBodies.softInvMass, which_particle), (double)(1.0f / M3_MIN_MASS), +1},
    {"particle mass limit", SCALAR(softBodies.softInvMass, which_particle), (double)(1.0f / M3_MASS_LIMIT), -1},
    {"particle kick", COMPONENT(softBodies.softKick, m3Vec3, which_particle, 0), (double)(M3_SPEED_LIMIT), +1},
    {"particle anchor", COMPONENT(softBodies.softAnchorLocal, m3Vec3, which_anchor, 1), (double)(M3_LOCAL_LIMIT), +1},
    {"edge rest length", SCALAR(softBodies.softEdgeRest, which_edge), (double)(M3_SOFT_EDGE_LIMIT), +1},
    {"edge rest length floor", SCALAR(softBodies.softEdgeRest, which_edge), (double)(0.0), -1},
    {"tet rest volume", SCALAR(softBodies.softTetRestV6, which_tet), (double)(M3_SOFT_TET_LIMIT), +1},
    {"tet rest volume below", SCALAR(softBodies.softTetRestV6, which_tet), (double)(-M3_SOFT_TET_LIMIT), -1},
    {"closed rest volume", SCALAR(softBodies.softRestVolume, which_soft), (double)(M3_SOFT_SHAPE_LIMIT), +1},
    {"closed rest volume floor", SCALAR(softBodies.softRestVolume, which_soft), (double)(0.0), -1},
    {"rest volume of a tet body", SCALAR(softBodies.softRestVolume, which_jelly), (double)(0.0), +1},
    // Positions, past which the step holds every body and particle.
    {"body position", POSITION(bodies.transforms, m3Transform, which_ball, 0), M3_POSITION_LIMIT, +1},
    {"particle position", POSITION(softBodies.softPos, m3Pos3, which_particle, 8), -M3_POSITION_LIMIT, -1},
    {"particle previous position", POSITION(softBodies.softPrev, m3Pos3, which_particle, 16), M3_POSITION_LIMIT, +1},
    {"particle bind position", POSITION(softBodies.softBindPos, m3Pos3, which_particle, 0), M3_POSITION_LIMIT, +1},
    // Water.
    {"water low corner", POSITION(water.waterLo, m3Pos3, which_pool, 0), (double)(-M3_POSITION_LIMIT), -1},
    {"water high corner", POSITION(water.waterHi, m3Pos3, which_pool, 16), (double)(M3_POSITION_LIMIT), +1},
    // The pool spans 4 to 6, 0 to 1 and 4 to 6 m: each high corner just
    // above its low one restores, one on it is refused.
    {"water extent x", POSITION(water.waterHi, m3Pos3, which_pool, 0), 4.0 + 0x1p-50, -1},
    {"water extent y", POSITION(water.waterHi, m3Pos3, which_pool, 8), 0x1p-1074, -1},
    {"water extent z", POSITION(water.waterHi, m3Pos3, which_pool, 16), 4.0 + 0x1p-50, -1},
    {"water density", SCALAR(water.waterDensity, which_pool), (double)(M3_DENSITY_LIMIT), +1},
    {"water linear drag", SCALAR(water.waterLinDrag, which_pool), (double)(0.0), -1},
    {"water angular drag", SCALAR(water.waterAngDrag, which_pool), (double)(0.0), -1},
    {"water flow", COMPONENT(water.waterFlow, m3Vec3, which_pool, 2), (double)(M3_SPEED_LIMIT), +1},
};
// clang-format on

static void Put(const Scene* s, uint8_t* snap, const Value* v, double x)
{
    uint8_t* at = At(s, snap, v->field, v->width, v->which, v->at);
    if (v->wide)
    {
        PutF64(at, x);
    }
    else
    {
        PutF32(at, (float)x);
    }
    // A character's radius and half height are also its capsule's, which
    // restore holds to them, so the capsule takes the same value.
    const m3World* w = s->world;
    int32_t capsule = w->bodies.bodyShapeHead[w->characters.charBody[s->hero]];
    uint8_t* geom = snap + HEADER_BYTES + m3StateFieldAt(w, F(shapes.shapeGeom)) +
                    sizeof(m3ShapeGeom) * (size_t)capsule;
    if (v->field == F(characters.charRadius) && v->which == which_hero)
    {
        PutF32(geom + offsetof(m3ShapeGeom, s), (float)x);
    }
    if (v->field == F(characters.charHalfHeight) && v->which == which_hero)
    {
        PutF32(geom + offsetof(m3ShapeGeom, v) + offsetof(m3Vec3, y), (float)x);
        PutF32(geom + offsetof(m3ShapeGeom, v2) + offsetof(m3Vec3, y), -(float)x);
    }
}

// The scene: a ball, a crate on a hinge, a gear, a pulley, a servo, a
// wheel, a generic joint, a coned spherical joint, one with its cone off
// and a rope from the ground to the crate, a kinematic rail, a
// character, a vehicle with a drivetrain, a closed lattice anchored to the
// crate, a lone particle, a tet body, a water volume and a steady wind.
static Scene Build(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.softBodyCapacity = 3;
    Scene s;
    memset(&s, 0, sizeof(s));
    s.world = NewWorld(&def);
    m3World* w = s.world;
    m3World_SetWind(w, (m3Vec3){1.0f, 0.0f, 0.0f}, 1.0f, 0.5f, 0.2f);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(w, &bd);
    (void)NewBoxShape(w, ground, &sd, (m3Vec3){50.0f, 1.0f, 50.0f});
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    m3BodyId crate = NewBody(w, &bd);
    (void)NewBoxShape(w, crate, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    bd.position = (m3Pos3){1.0, 1.5, 0.0};
    m3BodyId ball = NewBody(w, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    (void)NewSphereShape(w, ball, &sd, &sphere);
    bd.position = (m3Pos3){0.0, 0.5, 1.0};
    m3BodyId tire = NewBody(w, &bd);
    m3Sphere small = {{0.0f, 0.0f, 0.0f}, 0.2f};
    (void)NewSphereShape(w, tire, &sd, &small);
    s.ball = ball.index1 - 1;

    m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
    jd.bodyIdA = ground;
    jd.bodyIdB = crate;
    jd.localAnchorA = (m3Vec3){0.0f, 2.0f, 0.0f};
    jd.localAnchorB = (m3Vec3){0.0f, 0.5f, 0.0f};
    jd.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
    jd.localAxisB = (m3Vec3){0.0f, 0.0f, 1.0f};
    jd.enableMotor = true;
    jd.motorSpeed = 1.0f;
    jd.maxMotorEffort = 5.0f;
    jd.enableLimit = true;
    jd.lowerAngle = -1.0f;
    jd.upperAngle = 1.0f;
    s.hinge = NewJoint(w, &jd).index1 - 1;
    m3GearJointDef jdGear = m3DefaultGearJointDef();
    jdGear.bodyIdA = crate;
    jdGear.bodyIdB = ball;
    jdGear.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
    jdGear.localAxisB = (m3Vec3){0.0f, 0.0f, 1.0f};
    jdGear.ratio = 2.0f;
    s.gear = NewJoint(w, &jdGear).index1 - 1;
    m3PulleyJointDef jdPulley = m3DefaultPulleyJointDef();
    jdPulley.bodyIdA = crate;
    jdPulley.bodyIdB = ball;
    jdPulley.groundAnchorA = (m3Pos3){0.0, 4.0, 0.0};
    jdPulley.groundAnchorB = (m3Pos3){1.0, 4.0, 0.0};
    jdPulley.ratio = 1.0f;
    s.pulley = NewJoint(w, &jdPulley).index1 - 1;
    m3MotorJointDef jdMotor = m3DefaultMotorJointDef();
    jdMotor.bodyIdA = ground;
    jdMotor.bodyIdB = ball;
    s.servo = NewJoint(w, &jdMotor).index1 - 1;
    m3WheelJointDef jdWheel = m3DefaultWheelJointDef();
    jdWheel.bodyIdA = crate;
    jdWheel.bodyIdB = tire;
    jdWheel.localAnchorA = (m3Vec3){0.0f, -0.5f, 1.0f};
    jdWheel.localAxisA = (m3Vec3){0.0f, -1.0f, 0.0f};
    jdWheel.localSpinAxisB = (m3Vec3){0.0f, 0.0f, 1.0f};
    m3JointId wheel = NewJoint(w, &jdWheel);
    s.wheel = wheel.index1 - 1;
    m3WheelJoint_SetSteeringHertz(w, wheel, 5.0f);
    m3WheelJoint_SetSteeringDampingRatio(w, wheel, 0.7f);
    m3WheelJoint_SetMaxSteeringTorque(w, wheel, 10.0f);
    m3WheelJoint_SetTargetSteeringAngle(w, wheel, 0.1f);
    m3WheelJoint_EnableSteering(w, wheel, true);
    m3GenericJointDef jdGeneric = m3DefaultGenericJointDef();
    jdGeneric.bodyIdA = ground;
    jdGeneric.bodyIdB = tire;
    jdGeneric.localAnchorA = (m3Vec3){0.0f, 0.5f, 1.0f};
    for (int32_t k = 0; k < 3; ++k)
    {
        jdGeneric.linearModes[k] = m3_axisFree;
        jdGeneric.angularModes[k] = m3_axisFree;
    }
    jdGeneric.linearModes[0] = m3_axisLimited;
    jdGeneric.linearLower[0] = -0.5f;
    jdGeneric.linearUpper[0] = 0.5f;
    jdGeneric.angularModes[1] = m3_axisLimited;
    jdGeneric.angularLower[1] = -0.25f;
    jdGeneric.angularUpper[1] = 0.25f;
    s.six = NewJoint(w, &jdGeneric).index1 - 1;
    m3SphericalJointDef jdSpherical = m3DefaultSphericalJointDef();
    jdSpherical.bodyIdA = ground;
    jdSpherical.bodyIdB = ball;
    jdSpherical.localAnchorA = (m3Vec3){1.0f, 2.0f, 0.0f};
    jdSpherical.enableCone = true;
    jdSpherical.coneAngle = 0.5f;
    s.cone = NewJoint(w, &jdSpherical).index1 - 1;
    jdSpherical.enableCone = false;
    jdSpherical.coneAngle = 0.0f;
    s.bare = NewJoint(w, &jdSpherical).index1 - 1;
    m3DistanceJointDef jdDistance = m3DefaultDistanceJointDef();
    jdDistance.bodyIdA = ground;
    jdDistance.bodyIdB = crate;
    jdDistance.minLength = 1.0f;
    jdDistance.maxLength = 2.0f;
    s.rope = NewJoint(w, &jdDistance).index1 - 1;

    bd = m3DefaultBodyDef();
    bd.type = m3_kinematicBody;
    bd.position = (m3Pos3){8.0, 1.0, 0.0};
    m3BodyId rail = NewBody(w, &bd);
    (void)NewBoxShape(w, rail, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    s.rail = rail.index1 - 1;

    m3CharacterDef cd = m3DefaultCharacterDef();
    cd.radius = 0.2f;
    cd.halfHeight = 0.3f;
    cd.position = (m3Pos3){-4.0, 1.0, -4.0};
    s.hero = NewCharacter(w, &cd).index1 - 1;

    bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, -6.0};
    m3BodyId chassis = NewBody(w, &bd);
    (void)NewBoxShape(w, chassis, &sd, (m3Vec3){0.8f, 0.2f, 0.4f});
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 4;
    for (int32_t k = 0; k < 4; ++k)
    {
        vd.wheels[k].anchor =
            (m3Vec3){(k & 1) != 0 ? 0.6f : -0.6f, -0.2f, (k & 2) != 0 ? 0.35f : -0.35f};
        vd.wheels[k].driven = true;
    }
    m3VehicleId car = NewVehicle(w, &vd);
    s.vehicle = car.index1 - 1;
    m3DrivetrainDef dd = m3DefaultDrivetrainDef();
    m3Vehicle_SetDrivetrain(w, car, &dd);

    m3SoftBodyDef jelly = m3DefaultSoftBodyDef();
    jelly.position = (m3Pos3){-2.0, 2.0, 2.0};
    jelly.countX = 2;
    jelly.countY = 2;
    jelly.countZ = 2;
    jelly.spacing = 0.25f;
    jelly.radius = 0.06f;
    jelly.pressure = 1.0f;
    m3SoftBodyId soft = NewSoftBody(w, &jelly);
    s.soft = soft.index1 - 1;
    CHECK(m3SoftBody_AnchorParticle(w, soft, 0, crate) == m3_success, "the lattice anchors");
    m3SoftBodyDef single = m3DefaultSoftBodyDef();
    single.position = (m3Pos3){-4.0, 2.0, 4.0};
    single.countX = 1;
    single.countY = 1;
    single.countZ = 1;
    single.radius = 0.06f;
    s.dot = NewSoftBody(w, &single).index1 - 1;
    m3SoftBodyDef tetDef = m3DefaultSoftBodyDef();
    tetDef.position = (m3Pos3){-6.0, 2.0, 4.0};
    tetDef.radius = 0.05f;
    const m3Vec3 corners[4] = {
        {0.0f, 0.0f, 0.0f}, {0.4f, 0.0f, 0.0f}, {0.0f, 0.4f, 0.0f}, {0.0f, 0.0f, 0.4f}};
    const uint16_t tet[4] = {0, 1, 2, 3};
    s.jelly = NewTetSoftBody(w, &tetDef, corners, 4, tet, 1).index1 - 1;

    m3WaterVolumeDef pool = m3DefaultWaterVolumeDef();
    pool.bounds.lowerBound = (m3Pos3){4.0, 0.0, 4.0};
    pool.bounds.upperBound = (m3Pos3){6.0, 1.0, 6.0};
    m3WaterVolumeId volume = NewWaterVolume(w, &pool);
    s.pool = m3WaterVolume_IsValid(w, volume) ? (int32_t)volume.index1 - 1 : -1;
    for (int32_t i = 0; i < 4; ++i)
    {
        (void)m3World_Step(w, 1.0f / 60.0f, 2);
    }
    return s;
}

// A distance joint's range is always on and is a length range: a snapshot
// with the rope's limit bit cleared, even over an ordered range, or with
// a negative minimum, is refused, as the setter refuses it, and the world
// is left as it was.
static void TestRopeRangeOnRestore(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean == NULL || edited == NULL)
    {
        free(clean);
        free(edited);
        m3DestroyWorld(world);
        return;
    }
    uint64_t hash = m3World_Hash(world);
    size_t limits = F(joints.jointLimits);
    size_t flags = F(joints.jointFlags);
    const struct
    {
        const char* name;
        bool limitBit;
        float minLength;
        float maxLength;
    } cases[] = {
        {"the bit cleared over an unordered range", false, 3.0f, 1.0f},
        {"the bit cleared over an ordered range", false, 1.0f, 2.0f},
        {"a negative minimum", true, -1.0f, 2.0f},
    };
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        memcpy(edited, clean, (size_t)size);
        uint8_t* bits = At(&s, edited, flags, sizeof(uint8_t), which_rope, 0);
        *bits = cases[c].limitBit ? (uint8_t)(*bits | M3_JOINT_LIMIT)
                                  : (uint8_t)(*bits & ~M3_JOINT_LIMIT);
        PutF32(At(&s, edited, limits, sizeof(m3Vec3), which_rope, 0), cases[c].minLength);
        PutF32(At(&s, edited, limits, sizeof(m3Vec3), which_rope, sizeof(float)),
               cases[c].maxLength);
        bool refused = m3World_Restore(world, edited, size) == m3_errorFormat;
        if (!refused)
        {
            printf("  rope: %s restores\n", cases[c].name);
        }
        CHECK(refused, "a rope range the setter refuses is refused on restore");
        CHECK(m3World_Hash(world) == hash, "and the world is left as it was");
    }
    CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash, "the clean rope restores");
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// The gear's drift wraps an angle into (-pi, pi] in constant time. It
// once stepped 2 pi at a time, which never ends once 2 pi is below the
// angle's spacing, and restore let in any finite gear spin: a snapshot
// with a spin of 1e30 hung the step.
static void TestGearDriftWrapsAnyAngle(void)
{
    const float seam = 2.0f * M3_PI;
    CHECK(m3WrapPi(0.5f) == 0.5f && m3WrapPi(M3_PI) == M3_PI, "an angle in range keeps its bits");
    CHECK(m3WrapPi(M3_PI + 0.5f) == (M3_PI + 0.5f) - seam &&
              m3WrapPi(-M3_PI - 0.5f) == (-M3_PI - 0.5f) + seam,
          "one past the seam takes one turn, as the step always did");
    CHECK(fabsf(m3WrapPi(7.0f * M3_PI + 0.25f) - (-M3_PI + 0.25f)) < 1.0e-5f &&
              fabsf(m3WrapPi(-100.0f) - (-100.0f + 32.0f * M3_PI)) < 1.0e-4f,
          "several turns come off at once");
    const float huge[4] = {1.0e8f, -1.0e8f, 1.0e30f, -3.0e38f};
    bool inRange = true;
    for (int32_t i = 0; i < 4; ++i)
    {
        float a = m3WrapPi(huge[i]);
        inRange = inRange && a >= -M3_PI && a <= M3_PI;
    }
    CHECK(inRange, "an angle too large to carry a phase still wraps into range");
}

// The snapshot with the case's value at its limit restores, the one with
// the next value past it is refused, and the world is left as it was.
static void CheckCase(const Scene* s, const uint8_t* clean, uint8_t* edited, int64_t size,
                      uint64_t hash, const Case* k)
{
    m3World* world = s->world;
    memcpy(edited, clean, (size_t)size);
    Put(s, edited, &k->value, k->limit);
    bool atLimit = m3World_Restore(world, edited, size) == m3_success;
    CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash, "back to the scene");
    memcpy(edited, clean, (size_t)size);
    Put(s, edited, &k->value, Past(k));
    bool pastRefused = m3World_Restore(world, edited, size) == m3_errorFormat;
    if (!atLimit || !pastRefused)
    {
        printf("  %s: at the limit %s, past it %s\n", k->name, atLimit ? "restores" : "is refused",
               pastRefused ? "is refused" : "restores");
    }
    CHECK(atLimit, "a value at its limit restores");
    CHECK(pastRefused, "one just past it is refused");
    CHECK(m3World_Hash(world) == hash, "and the world is left as it was");
}

static void TestBoundsAtTheirEdges(void)
{
    Scene s = Build();
    m3World* world = s.world;
    m3Counters counters = m3World_GetCounters(world);
    CHECK(counters.misuseCount == 0 && counters.jointCount == 9 && counters.vehicleCount == 1 &&
              counters.softBodyCount == 3 && counters.characterCount == 1 && s.pool >= 0 &&
              world->softBodies.softAnchorCount[s.soft] == 1 &&
              world->vehicles.vehDtActive[s.vehicle] == 1,
          "the scene builds");
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean == NULL || edited == NULL)
    {
        free(clean);
        free(edited);
        m3DestroyWorld(world);
        return;
    }
    uint64_t hash = m3World_Hash(world);
    for (size_t c = 0; c < sizeof(s_cases) / sizeof(s_cases[0]); ++c)
    {
        CheckCase(&s, clean, edited, size, hash, &s_cases[c]);
    }
    // The cosine of the steepest slope limit a character takes, 1.5 rad.
    const Case cosineFloor = {"slope cosine floor", SCALAR(characters.charCosSlope, which_hero),
                              (double)m3ComputeCosSin(1.5f).c, -1};
    CheckCase(&s, clean, edited, size, hash, &cosineFloor);
    CHECK(m3World_GetCounters(world).misuseCount == 0, "no refusal counted as misuse");
    printf("restore bounds: %d values at and past their limits\n",
           (int)(sizeof(s_cases) / sizeof(s_cases[0])) + 1);
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// A character's ground normal is none or a contact's unit normal: a unit
// one restores, one a tenth longer is refused with the world left as it
// was.
static void TestGroundNormalLength(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean != NULL && edited != NULL)
    {
        uint64_t hash = m3World_Hash(world);
        const Value normal = COMPONENT(characters.charGroundNormal, m3Vec3, which_hero, 1);
        memcpy(edited, clean, (size_t)size);
        Put(&s, edited, &normal, 1.0);
        CHECK(Restore(world, edited, size), "a unit ground normal restores");
        CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash, "back to the scene");
        memcpy(edited, clean, (size_t)size);
        Put(&s, edited, &normal, 1.1);
        CHECK(m3World_Restore(world, edited, size) == m3_errorFormat, "a longer one is refused");
        CHECK(m3World_Hash(world) == hash && m3World_GetCounters(world).misuseCount == 0,
              "and the world is left as it was, with no misuse counted");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// Create stores a vehicle wheel's direction normalized, so restore takes
// one whose squared length is within 1e-5 of 1: a unit one and one a few
// ulps long restore, and one a twentieth short, which create takes and
// would normalize, is refused with the world left as it was, as is one
// just past the band.
static void TestWheelDirectionLength(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean != NULL && edited != NULL)
    {
        uint64_t hash = m3World_Hash(world);
        const Value down = COMPONENT(vehicles.vehWheelDir, m3Vec3, which_firstWheel, 1);
        const double kept[] = {-1.0, -1.000002};
        for (size_t k = 0; k < sizeof(kept) / sizeof(kept[0]); ++k)
        {
            memcpy(edited, clean, (size_t)size);
            Put(&s, edited, &down, kept[k]);
            CHECK(Restore(world, edited, size), "a wheel direction of unit length restores");
            CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash, "back to the scene");
        }
        const double refused[] = {-0.95, -1.00001};
        for (size_t k = 0; k < sizeof(refused) / sizeof(refused[0]); ++k)
        {
            memcpy(edited, clean, (size_t)size);
            Put(&s, edited, &down, refused[k]);
            CHECK(m3World_Restore(world, edited, size) == m3_errorFormat,
                  "a wheel direction off unit length is refused");
            CHECK(m3World_Hash(world) == hash && m3World_GetCounters(world).misuseCount == 0,
                  "and the world is left as it was, with no misuse counted");
        }
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// Soft rest values far past any create gives, and a wheel compression far
// past its rest length: restore refuses each with the world left as it
// was and no misuse counted, and the world it keeps steps two seconds
// with every body and particle finite.
static void TestFarRestValuesAreRefused(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean != NULL && edited != NULL)
    {
        const struct
        {
            const char* name;
            Value value;
            double far;
        } cases[] = {
            {"a far negative edge rest length", SCALAR(softBodies.softEdgeRest, which_edge),
             -1.0e29},
            {"a far edge rest length", SCALAR(softBodies.softEdgeRest, which_edge), 1.0e29},
            {"a far tet rest volume", SCALAR(softBodies.softTetRestV6, which_tet), 1.0e30},
            {"a far closed rest volume", SCALAR(softBodies.softRestVolume, which_soft), 1.0e30},
            {"a far wheel compression", SCALAR(vehicles.vehWheelCompression, which_firstWheel),
             1.0e30},
        };
        uint64_t hash = m3World_Hash(world);
        for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c)
        {
            memcpy(edited, clean, (size_t)size);
            Put(&s, edited, &cases[c].value, cases[c].far);
            if (m3World_Restore(world, edited, size) != m3_errorFormat)
            {
                printf("  %s restores\n", cases[c].name);
                s_failures += 1;
            }
        }
        CHECK(m3World_Hash(world) == hash && m3World_GetCounters(world).misuseCount == 0,
              "each is refused, the world left as it was and no misuse counted");
        bool finite = true;
        for (int32_t i = 0; i < 120; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
            {
                finite = finite && (world->bodies.bodyPool.alive[b] == 0 ||
                                    (m3FiniteV3(world->bodies.linearVelocities[b]) &&
                                     m3FiniteV3(world->bodies.angularVelocities[b])));
            }
            for (int32_t k = 0; k < world->softBodies.softBodyCapacity * M3_MAX_SOFTBODY_PARTICLES;
                 ++k)
            {
                m3Pos3 p = world->softBodies.softPos[k];
                finite = finite && isfinite(p.x) && isfinite(p.y) && isfinite(p.z);
            }
        }
        CHECK(finite, "and the world it keeps steps with every body and particle finite");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// A kinematic body at the kinematic limit, a free lattice and a lone
// particle moving outward, all restored just inside the position limit,
// cross it in one step: the step holds them within it, and the world it
// made snapshots and restores in a second world, which steps on alike.
static void TestStepHoldsWithinTheLimit(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t room = m3World_GetSnapshotSize(world);
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)room);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    if (snap == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    double start = M3_POSITION_LIMIT - 1.0e9;
    PutF64(At(&s, snap, F(bodies.transforms), sizeof(m3Transform), which_rail, 0), start);
    PutF32(At(&s, snap, F(bodies.linearVelocities), sizeof(m3Vec3), which_rail, 0),
           M3_KINEMATIC_SPEED_LIMIT);
    int32_t particles = world->softBodies.softParticleCount[s.soft];
    for (int32_t i = 0; i < particles; ++i)
    {
        size_t at = sizeof(m3Pos3) * (size_t)(s.soft * M3_MAX_SOFTBODY_PARTICLES + i);
        PutF64(At(&s, snap, F(softBodies.softPos), 1, which_world, at), M3_POSITION_LIMIT - 1024.0);
        PutF64(At(&s, snap, F(softBodies.softPrev), 1, which_world, at), M3_POSITION_LIMIT - 1.0e4);
    }
    // The wind stills, so nothing slows the particles but the speed cap.
    PutF32(At(&s, snap, F(windSpeed), sizeof(float), which_world, 0), 0.0f);
    // A lone particle, free of any constraint, at the world's speed cap.
    size_t dot = sizeof(m3Pos3) * (size_t)(s.dot * M3_MAX_SOFTBODY_PARTICLES);
    PutF64(At(&s, snap, F(softBodies.softPos), 1, which_world, dot), M3_POSITION_LIMIT - 1024.0);
    PutF64(At(&s, snap, F(softBodies.softPrev), 1, which_world, dot), M3_POSITION_LIMIT - 1.0e4);
    // The lattice lets go of the crate, so it moves as a whole.
    uint8_t* anchors = At(&s, snap, F(softBodies.softAnchorCount), sizeof(int32_t), which_soft, 0);
    int32_t none = 0;
    memcpy(anchors, &none, sizeof(none));
    CHECK(Restore(world, snap, size), "a world just inside the position limit restores");
    // A 10 s step: the particles at the world's speed cap cross too.
    (void)m3World_Step(world, 10.0f, 2);
    double x = world->bodies.transforms[s.rail].p.x;
    CHECK(x <= M3_POSITION_LIMIT && x > M3_POSITION_LIMIT - 1.0e3,
          "the step holds the body on the limit");
    bool within = true;
    for (int32_t i = 0; i < particles; ++i)
    {
        within = within && world->softBodies.softPos[s.soft * M3_MAX_SOFTBODY_PARTICLES + i].x <=
                               M3_POSITION_LIMIT;
    }
    CHECK(within, "every lattice particle stays within it");
    double dotX = world->softBodies.softPos[s.dot * M3_MAX_SOFTBODY_PARTICLES].x;
    CHECK(dotX <= M3_POSITION_LIMIT && dotX > M3_POSITION_LIMIT - 1.0e3,
          "and the lone particle is held on it");

    Scene twin = Build();
    size = Snapshot(world, snap, room);
    CHECK(size > 0 && Restore(twin.world, snap, size),
          "the world the step made restores in a second world");
    CHECK(m3World_Hash(twin.world) == m3World_Hash(world), "to the same state");
    (void)m3World_Step(world, 1.0f, 2);
    (void)m3World_Step(twin.world, 1.0f, 2);
    CHECK(m3World_Hash(twin.world) == m3World_Hash(world), "and both step on alike");
    size = Snapshot(world, snap, room);
    CHECK(size > 0 && Restore(twin.world, snap, size), "held on the limit, it restores again");
    free(snap);
    m3DestroyWorld(twin.world);
    m3DestroyWorld(world);
}

// The hold's scale alone can round a component a hair past the bound for
// some positions past it; the clamp after it keeps every one within, the
// direction kept.
static void TestHoldRoundsWithin(void)
{
    const double past[] = {1847433736937232.5, 1945270695553922.2, 1289781614590485.5};
    bool within = true;
    for (size_t i = 0; i < sizeof(past) / sizeof(past[0]); ++i)
    {
        m3Pos3 held = m3HoldPosition((m3Pos3){past[i], -0.5 * past[i], 0.0});
        within = within && held.x <= M3_POSITION_LIMIT && held.x > M3_POSITION_LIMIT - 1.0e3 &&
                 fabs(held.y + 0.5 * held.x) <= 1.0e3 && held.z == 0.0;
    }
    CHECK(within, "a held position lands within the bound, direction kept");
    m3Pos3 inside = {M3_POSITION_LIMIT, -M3_POSITION_LIMIT, 1.0};
    m3Pos3 kept = m3HoldPosition(inside);
    CHECK(memcmp(&kept, &inside, sizeof(kept)) == 0, "one within it is unchanged");
}

// A servo target within reach of its kinematic body restores; one just
// past it is refused.
static void TestTargetReach(void)
{
    Scene s = Build();
    m3World* world = s.world;
    int64_t size = SnapshotBytes(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    if (clean == NULL || edited == NULL)
    {
        free(clean);
        free(edited);
        m3DestroyWorld(world);
        return;
    }
    uint64_t hash = m3World_Hash(world);
    const double reach[2] = {M3_TARGET_REACH_LIMIT,
                             nextafter(M3_TARGET_REACH_LIMIT, 2.0 * M3_TARGET_REACH_LIMIT)};
    bool restored[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        memcpy(edited, clean, (size_t)size);
        m3Transform target = world->bodies.transforms[s.rail];
        target.p.x += reach[k];
        *At(&s, edited, F(bodies.bodyHasTarget), 1, which_rail, 0) = 1;
        memcpy(At(&s, edited, F(bodies.bodyTarget), sizeof(m3Transform), which_rail, 0), &target,
               sizeof(target));
        restored[k] = m3World_Restore(world, edited, size) == m3_success;
        CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash, "back to the scene");
    }
    CHECK(restored[0], "a servo target at its reach restores");
    CHECK(!restored[1], "one just past it is refused");
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// Twelve boxes at the size and density limits and a sphere of radius 1
// make a body of 9.6e19 kg; the sphere grown to 1e4 m takes it past the
// mass limit, which restore refuses as the create would.
static void TestBodyMassLimit(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId heavy = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = M3_DENSITY_LIMIT;
    for (int32_t i = 0; i < 12; ++i)
    {
        (void)NewBoxShape(world, heavy, &sd,
                          (m3Vec3){M3_LOCAL_LIMIT, M3_LOCAL_LIMIT, M3_LOCAL_LIMIT});
    }
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    m3ShapeId ball = NewSphereShape(world, heavy, &sd, &sphere);
    CHECK(m3Shape_IsValid(world, ball), "the body builds below the mass limit");
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    if (snap == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    CHECK(Restore(world, snap, size), "it restores");
    uint64_t hash = m3World_Hash(world);
    int64_t at = m3StateFieldAt(world, F(shapes.shapeGeom));
    float grown = M3_LOCAL_LIMIT;
    memcpy(snap + HEADER_BYTES + at + sizeof(m3ShapeGeom) * (size_t)(ball.index1 - 1) +
               offsetof(m3ShapeGeom, s),
           &grown, sizeof(grown));
    CHECK(m3World_Restore(world, snap, size) == m3_errorFormat,
          "the sphere grown past the mass limit is refused");
    CHECK(m3World_Hash(world) == hash, "and the world is left as it was");
    free(snap);
    m3DestroyWorld(world);
}

// A sphere uses neither the second point nor the last float of its geometry.
// A negative zero there compares equal to the zero its create writes, but it
// would give the world another hash.
static void TestUnusedGeometry(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    m3ShapeId ball = NewSphereShape(world, NewBody(world, &bd), &sd, &sphere);
    uint64_t hash = m3World_Hash(world);
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    if (snap != NULL)
    {
        PutF32(snap + HEADER_BYTES + m3StateFieldAt(world, F(shapes.shapeGeom)) +
                   sizeof(m3ShapeGeom) * (size_t)(ball.index1 - 1) + offsetof(m3ShapeGeom, s2),
               -0.0f);
        CHECK(m3World_Restore(world, snap, size) == m3_errorFormat,
              "a negative zero in an unused field is refused");
        CHECK(m3World_Hash(world) == hash, "and the world is left as it was");
    }
    free(snap);
    m3DestroyWorld(world);
}

// The same in the slots of a joint that its type does not use.
static void TestUnusedJointSlots(void)
{
    static const Value places[] = {
        COMPONENT(joints.jointLimits, m3Vec3, which_hinge, 2),
        COMPONENT(joints.jointMotor, m3Vec3, which_hinge, 2),
        COMPONENT(joints.jointTargetQ, m3Quat, which_hinge, 0),
        SCALAR(joints.jointTargetScalar, which_gear),
    };
    Scene s = Build();
    uint64_t hash = m3World_Hash(s.world);
    int64_t size = SnapshotBytes(s.world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL, "the buffer comes");
    for (size_t k = 0; snap != NULL && k < sizeof(places) / sizeof(places[0]); ++k)
    {
        CHECK(Snapshot(s.world, snap, size) == size, "snapshot taken");
        Put(&s, snap, &places[k], -0.0);
        CHECK(m3World_Restore(s.world, snap, size) == m3_errorFormat,
              "a negative zero in an unused slot of a joint is refused");
        CHECK(m3World_Hash(s.world) == hash, "and the world is left as it was");
    }
    free(snap);
    m3DestroyWorld(s.world);
}

// Reverse needs a reverse ratio: SetGear refuses -1 while the ratio is 0,
// and no other call selects reverse. A snapshot with the gear byte set to
// -1 restores only while the drivetrain has a reverse ratio.
static m3Result RestoreInReverse(m3World* world, int32_t vehicle, float reverseRatio, bool* kept)
{
    m3VehicleId car = {(uint32_t)vehicle + 1u, world->vehicles.vehPool.generations[vehicle]};
    m3DrivetrainDef dd = m3DefaultDrivetrainDef();
    dd.reverseRatio = reverseRatio;
    m3Vehicle_SetDrivetrain(world, car, &dd);
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    if (snap == NULL)
    {
        return m3_errorFormat;
    }
    uint64_t hash = m3World_Hash(world);
    snap[HEADER_BYTES + m3StateFieldAt(world, F(vehicles.vehDtGear)) + vehicle] = 0xFFu;
    m3Result result = m3World_Restore(world, snap, size);
    *kept = m3World_Hash(world) == hash;
    free(snap);
    return result;
}

static void TestReverseNeedsARatio(void)
{
    Scene s = Build();
    bool kept = false;
    CHECK(RestoreInReverse(s.world, s.vehicle, 3.2f, &kept) == m3_success,
          "reverse restores on a drivetrain with a reverse ratio");
    CHECK(RestoreInReverse(s.world, s.vehicle, 0.0f, &kept) == m3_errorFormat && kept,
          "reverse with no reverse ratio is refused, and the world is left as it was");
    m3DestroyWorld(s.world);
}

// A body turned kinematic has no mass, as one created kinematic, and its
// snapshot restores to the same state.
static void TestTypeChangeMass(void)
{
    Scene s = Build();
    m3World* world = s.world;
    m3BodyId ball = {(uint32_t)s.ball + 1u, world->bodies.bodyPool.generations[s.ball]};
    CHECK(m3Body_SetType(world, ball, m3_kinematicBody) == m3_success, "the ball turns kinematic");
    CHECK(m3Body_GetMass(world, ball) == 0.0f, "a body turned kinematic has no mass");
    Scene twin = Build();
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size && Restore(twin.world, snap, size),
          "its world restores in a second world");
    CHECK(m3World_Hash(twin.world) == m3World_Hash(world), "to the same state");
    free(snap);
    m3DestroyWorld(twin.world);
    m3DestroyWorld(world);
}

int main(void)
{
    TestBoundsAtTheirEdges();
    TestGroundNormalLength();
    TestWheelDirectionLength();
    TestFarRestValuesAreRefused();
    TestStepHoldsWithinTheLimit();
    TestHoldRoundsWithin();
    TestTargetReach();
    TestBodyMassLimit();
    TestUnusedGeometry();
    TestUnusedJointSlots();
    TestTypeChangeMass();
    TestReverseNeedsARatio();
    TestGearDriftWrapsAnyAngle();
    TestRopeRangeOnRestore();
    if (s_failures == 0)
    {
        printf("test_restore_bounds: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
