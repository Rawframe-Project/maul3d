// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How a step shares its work with the host's threads. Its first round of work
// that is worth a worker wakes them by a task, and they stay for the rounds that
// follow soon: waiting costs processor time, and so does a wake. Where the
// calling thread will be alone for longer than about two such calls take, they
// leave, and the next round calls them again by a task of its own. One task is
// pending at any time.

#ifndef MAUL3D_SRC_PARALLEL_H
#define MAUL3D_SRC_PARALLEL_H

#include "world_internal.h"

#include <stdalign.h>

// One stage of a staged run: fn over the items [0, itemCount), cut into
// blocks of grain items. A stage of no items is skipped.
typedef struct m3Stage
{
    m3TaskFunction* fn;
    void* context;
    int32_t itemCount;
    int32_t grain;
} m3Stage;

// Writes stage index of a staged run: a pure function of the index and
// the context, which every thread of the run calls.
typedef void m3DescribeStage(int32_t index, void* context, m3Stage* out);

// A staged run's shared state. `state` holds the open stage in its high
// half and the next block to take in its low half; `done` counts the
// open stage's finished blocks. Whoever finishes the last block resets
// `done` and opens the next stage, so every write of a stage happens
// before any read of the next.
typedef struct m3StageRun
{
    m3DescribeStage* describe;
    void* context;
    int32_t count;
    // Each counter on a cache line of its own: the finishing threads bump
    // `done` while the waiting ones read `state`.
    alignas(64) volatile long long state;
    alignas(64) volatile long done;
} m3StageRun;

typedef struct m3TaskCall
{
    m3TaskFunction* fn;
    void* context;
} m3TaskCall;

// The host's threads of one step. Each range that the host runs of the crew's
// task joins the open round, waits for the next, and leaves when the crew is
// sent home, which happens before a gap that would take longer than to call it
// again. `round` is odd while a round is open, and `inside` counts the
// ranges that may be reading `run`.
typedef struct m3Crew
{
    m3StageRun run;
    alignas(64) volatile long round;
    alignas(64) volatile long inside;
    alignas(64) volatile long home;
    alignas(64) volatile long arrived; // the ranges begun on other threads
    double firstAfter;                 // from the call to the first of them, ms
    double hookTook;                   // how long the host's hook took to call them
    double calledAt;
    double closedAt; // when the last round ended
    double stay;     // the longest gap that threads stay for
    bool called;
    void* task;        // what the host's hook returned
    m3TaskCall call;   // what the task runs
    uint64_t stepping; // the thread that steps the world (m3ThisThread)
} m3Crew;

// Makes crew the one of the step that begins, without a thread yet.
void m3GatherCrew(m3World* world, m3Crew* crew);

// Lets the threads go, and waits until the host has them back. Once a step, when
// it has no more work to share.
void m3SendCrewHome(m3World* world);

// A round of m3RunTasks goes over in at most about so many blocks, enough that
// threads of different speed end together.
#define M3_TASK_BLOCKS 32

// Runs fn over [0, itemCount) in blocks of at least minRange, on the crew. The
// caller has checked that the task hooks are installed. Each block runs in the
// library's floating-point environment on whatever thread takes it, and the
// hooks themselves in the host's. Results never depend on the split or the order:
// a build with assertions takes the items one by one from the last.
void m3RunTasks(m3World* world, m3TaskFunction* fn, void* ctx, int32_t itemCount, int32_t minRange);

// Runs stages 0 .. count - 1 in order, each finished before the next one
// starts, the blocks of a stage in any order on any thread; a block may
// write only slots no other block of its stage reads or writes, so the
// split never changes the result. The thread that steps the world takes blocks
// like the crew's, and whoever finishes a stage's last block opens the next one.
// No thread waits on one that has not started, so the run finishes whether the
// host runs the crew's ranges at once, one after another, inside enqueueTask, or
// not before finishTask. Without hooks each stage runs whole, in order, on the
// calling thread. So does a run whose stages go over fewer than M3_STAGED_LEAST
// different items: waking a worker takes longer.
#define M3_STAGED_LEAST 128
void m3RunStages(m3World* world, int32_t count, m3DescribeStage* describe, void* context,
                 int32_t items);

#endif // MAUL3D_SRC_PARALLEL_H
