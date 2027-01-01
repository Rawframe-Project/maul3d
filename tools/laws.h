// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the laws of tools/laws.c share.

#ifndef MAUL3D_TOOLS_LAWS_H
#define MAUL3D_TOOLS_LAWS_H

#include "maul3d/maul3d.h"

#define LAW_PI 3.14159265358979323846

// The step rates and places that the laws are asked at, and the sizes in meters.
typedef struct LawSetting
{
    double hz;
    int32_t substeps;
    double at; // how far from the world's origin
} LawSetting;

enum
{
    LAW_SETTINGS = 6,
    LAW_SIZES = 5,
};

extern const LawSetting k_lawSettings[LAW_SETTINGS];
extern const float k_lawSizes[LAW_SIZES];

enum
{
    LAW_KNOWN = 256, // the most misses that a law can have on file
};

// One case that tools/laws.txt knows to miss: by how many times its tolerance, and its name.
typedef struct LawMiss
{
    double share;
    bool met;
    char where[128];
} LawMiss;

typedef struct Law
{
    const char* name;
    int32_t cases;
    int32_t misses;
    int32_t wrong; // misses that are not on file, or worse than there
    double worst;  // of its tolerance
    double error;
    double tolerance;
    char where[128];
    int32_t knownCases; // as many as the file says are asked, or -1
    int32_t knownCount;
    LawMiss known[LAW_KNOWN];
} Law;

// A share that says that the scene itself went wrong: something fell over, went through, never
// met what it had to meet, or is not a number.
#define LAW_BROKEN 1.0e30

#if defined(__GNUC__)
__attribute__((format(printf, 4, 5)))
#endif
void LawAsk(Law* law, double error, double tolerance, const char* format, ...);

// The error, or no number where what the law is about did not happen.
double LawIf(bool happened, double error);

void LawMust(m3Result result, const char* what);
m3World* LawNewWorld(const m3WorldDef* def);
// Stops where a world had no room for the contacts of what touches: no law holds there.
void LawHasRoom(const m3World* world);

m3World* LawWorld(double gravity);
void LawGo(m3World* world, const LawSetting* s, int32_t steps);
m3BodyId LawBody(m3World* world, m3BodyType type, m3Pos3 at);
m3BodyId LawBall(m3World* world, m3Pos3 at, float radius, float friction, float bounce);
m3BodyId LawBox(m3World* world, m3BodyType type, m3Pos3 at, m3Vec3 half, float friction);
double LawLength(m3Vec3 v);
double LawDensity(void); // of a shape that nothing else is said of

// The laws of tools/laws_scenes.c.
void LawShots(Law* law);
void LawPress(Law* law);
void LawBelt(Law* law);
void LawChain(Law* law);
void LawFloat(Law* law);
void LawMotor(Law* law);
void LawTurned(Law* law);
void LawIce(Law* law);
void LawStruck(Law* law);
void LawHits(Law* law);
void LawCrowd(Law* law);

// The laws of tools/laws_heaps.c.
void LawHeap(Law* law);
void LawQuiet(Law* law);

// What a body has of energy by its velocities.
double LawEnergyOf(const m3World* world, m3BodyId body);

// What it has of angular momentum about a point, added to out.
void LawAddTurning(const m3World* world, m3BodyId body, m3Pos3 about, double out[3]);

// When a free body that spins about nearly one of its axes first spins the other way about
// that axis, by Euler's equations, or longest.
double LawFirstFlip(const double inertia[3], const double spin[3], int32_t axis, double longest);

#endif // MAUL3D_TOOLS_LAWS_H
