// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the groups of ground_search share: a sequence of random numbers, the
// count of a group, and worlds with bodies that do not see each other.

#ifndef MAUL3D_TOOLS_GROUND_SEARCH_H
#define MAUL3D_TOOLS_GROUND_SEARCH_H

#include "maul3d/shape.h"
#include "maul3d/world.h"

#define SEARCH_WORST 10

// A body that a group lists: how bad it is, and what it was.
typedef struct SearchFinding
{
    double score;
    char what[200];
} SearchFinding;

// The count of one group.
typedef struct SearchTally
{
    int32_t bodies;
    int32_t faults; // a body that is not where or how it has to be
    int32_t harms;  // of these, what a player sees at once
    double highest; // the highest a body went over where it belongs, in meters
    SearchFinding worst[SEARCH_WORST];
} SearchTally;

// Random numbers that are the same in every run.
typedef struct SearchRandom
{
    uint64_t state;
} SearchRandom;

SearchRandom SearchSeed(uint64_t seed, uint64_t scene);
double SearchBetween(SearchRandom* random, double low, double high);
int32_t SearchPick(SearchRandom* random, int32_t count); // 0 to count - 1
bool SearchChance(SearchRandom* random, double share);

// The larger of two measures, and what is no number where one of them is none.
double SearchMost(double a, double b);

// Counts a body. score is its worst measure over that measure's limit: over
// 1, or no number, it is a fault. A harm is one too.
void SearchCount(SearchTally* tally, double score, bool harm, const char* format, ...);

// Stops the program where the library refuses: a search that lost a body
// must not pass.
void SearchCheck(m3Result result);

// Worlds that take their steps in SearchSteps. All worlds that live at one
// time have one def.
m3World* SearchWorld(const m3WorldDef* def);
m3BodyId SearchBody(m3World* world, m3BodyType type, m3Pos3 at, m3Quat turn);
void SearchSteps(m3World* world, int32_t count);

// Steps a world and, after every step, restores its snapshot into a second
// world, which has to take it, to write the same bytes and to step on to the
// same hash. Returns what went wrong, or NULL, and the steps taken.
const char* SearchRestored(m3World* world, const m3WorldDef* def, int32_t count, int32_t* steps);

// A shape def for a moving body: it meets the ground and no other body.
m3ShapeDef SearchLoose(void);

// A group: its name and one scene of it.
typedef void SearchScene(SearchTally* tally, uint64_t seed, int32_t scene);

SearchScene SearchCavities; // bodies set down on voxel floors that are hollow below
SearchScene SearchEdges;    // bodies on an edge or a corner over the borders of such floors
SearchScene SearchSliding;  // bodies that slide over such floors
SearchScene SearchPits;     // bodies dropped into pits they fit in
SearchScene SearchBuried;   // bodies set deep into whole voxel ground
SearchScene SearchDeep;     // slow bodies that no step may bring deeper into rough ground
SearchScene SearchLong;     // slow long and flat bodies that no step may bring deeper
SearchScene SearchRough;    // fast bodies on rough ground, every step through a snapshot
SearchScene SearchMovers;   // capsules of a game sunk in a floor of a hundred boxes

#endif
