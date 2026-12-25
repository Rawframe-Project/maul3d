// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The task dispatch every parallel phase goes through.

#ifndef MAUL3D_SRC_PARALLEL_H
#define MAUL3D_SRC_PARALLEL_H

#include "world_internal.h"

// Runs fn over [0, itemCount) in ranges of at least minRange through the
// host's task hooks, which the caller has checked are installed. Each
// range runs in the library's floating-point environment on whatever
// thread the host gives it, and the hooks themselves in the host's.
// Results never depend on the split.
void m3RunTasks(m3World* world, m3TaskFunction* fn, void* ctx, int32_t itemCount, int32_t minRange);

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

// Runs stages 0 .. count - 1 in order, each finished before the next one
// starts, the blocks of a stage in any order on any thread; a block may
// write only slots no other block of its stage reads or writes, so the
// split never changes the result. With the task hooks the whole run is
// ONE task: each range the host runs joins the calling thread in taking
// blocks, and whoever finishes a stage's last block opens the next one.
// No thread waits on one that has not started, so the run finishes
// whether the host runs the ranges at once, one after another, inside
// enqueueTask, or not before finishTask. Without hooks each stage runs
// whole, in order, on the calling thread. So does a run whose stages go over
// fewer than M3_STAGED_LEAST different items: waking a worker takes longer.
#define M3_STAGED_LEAST 128
void m3RunStages(m3World* world, int32_t count, m3DescribeStage* describe, void* context,
                 int32_t items);

#endif // MAUL3D_SRC_PARALLEL_H
