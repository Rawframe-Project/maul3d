// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The task dispatch: the host's hooks run in the host's floating-point
// environment, and every range they run enters the library's.

#include "parallel.h"

#include "fpenv.h"

#if defined(_MSC_VER)
#include <intrin.h>
#endif

// One dispatch's body and context, which every range the host runs
// shares.
typedef struct TaskCall
{
    m3TaskFunction* fn;
    void* context;
} TaskCall;

typedef struct TaskRange
{
    const TaskCall* call;
    int32_t start;
    int32_t end;
} TaskRange;

static M3_NOINLINE void RunRange(void* context)
{
    const TaskRange* range = (const TaskRange*)context;
    range->call->fn(range->start, range->end, range->call->context);
}

// What the host's hooks run, on a thread in any floating-point mode: the
// range inside the library's environment.
static void RunInEnvironment(int32_t start, int32_t end, void* context)
{
    TaskRange range = {(const TaskCall*)context, start, end};
    m3FloatEnvRun(RunRange, &range);
}

// The hooks are host code: they run in the host's environment, each
// through a helper whose body is only that call.
static M3_NOINLINE void* Enqueue(const m3World* world, TaskCall* call, int32_t itemCount,
                                 int32_t minRange)
{
    m3FloatHost host = m3FloatHostEnter();
    void* task =
        world->enqueueTask(RunInEnvironment, itemCount, minRange, call, world->userTaskContext);
    m3FloatHostLeave(host);
    return task;
}

static M3_NOINLINE void Finish(const m3World* world, void* task)
{
    m3FloatHost host = m3FloatHostEnter();
    world->finishTask(task, world->userTaskContext);
    m3FloatHostLeave(host);
}

void m3RunTasks(m3World* world, m3TaskFunction* fn, void* ctx, int32_t itemCount, int32_t minRange)
{
    TaskCall call = {fn, ctx};
    Finish(world, Enqueue(world, &call, itemCount, minRange));
}

// --- Staged runs ---------------------------------------------------------------

// How many ranges a staged run offers the host: each range the host runs
// is one more thread taking blocks, and one that starts after the run
// ends returns at once.
enum
{
    M3_STAGE_RANGES = 64
};

// A staged run's shared state. `state` holds the open stage in its high
// half and the next block to take in its low half; `done` counts the
// open stage's finished blocks. Whoever finishes the last block resets
// `done` and opens the next stage, so every write of a stage happens
// before any read of the next.
typedef struct StageRun
{
    m3DescribeStage* describe;
    void* context;
    int32_t count;
    // Each counter on a cache line of its own: the finishing threads bump
    // `done` while the waiting ones read `state`.
    alignas(64) volatile long long state;
    alignas(64) volatile long done;
} StageRun;

static long long LoadState(StageRun* run)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange64(&run->state, 0, 0);
#else
    return __atomic_load_n(&run->state, __ATOMIC_ACQUIRE);
#endif
}

static void StoreState(StageRun* run, long long value)
{
#if defined(_MSC_VER)
    (void)_InterlockedExchange64(&run->state, value);
#else
    __atomic_store_n(&run->state, value, __ATOMIC_RELEASE);
#endif
}

M3_NODISCARD static bool TakeBlock(StageRun* run, long long seen)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange64(&run->state, seen + 1, seen) == seen;
#else
    return __atomic_compare_exchange_n(&run->state, &seen, seen + 1, false, __ATOMIC_ACQ_REL,
                                       __ATOMIC_ACQUIRE);
#endif
}

static long FinishBlock(StageRun* run)
{
#if defined(_MSC_VER)
    return _InterlockedIncrement(&run->done);
#else
    return __atomic_add_fetch(&run->done, 1, __ATOMIC_ACQ_REL);
#endif
}

static void ResetDone(StageRun* run)
{
#if defined(_MSC_VER)
    (void)_InterlockedExchange(&run->done, 0);
#else
    __atomic_store_n(&run->done, 0, __ATOMIC_RELAXED);
#endif
}

// A short wait while another thread finishes a stage's last blocks.
static void Pause(void)
{
#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
    _mm_pause();
#elif defined(_MSC_VER) && defined(_M_ARM64)
    __yield();
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    __asm__ __volatile__("yield");
#endif
}

static int32_t BlocksOf(const m3Stage* stage)
{
    int32_t grain = stage->grain > 0 ? stage->grain : 1;
    return stage->itemCount > 0 ? (stage->itemCount + grain - 1) / grain : 0;
}

// The first stage at or after index that has work, or count.
static int32_t NextWithWork(const StageRun* run, int32_t index)
{
    for (; index < run->count; ++index)
    {
        m3Stage stage;
        run->describe(index, run->context, &stage);
        if (BlocksOf(&stage) > 0)
        {
            return index;
        }
    }
    return run->count;
}

// Takes and runs blocks until every stage is done.
static void JoinRun(StageRun* run)
{
    for (;;)
    {
        long long seen = LoadState(run);
        int32_t index = (int32_t)(seen >> 32);
        if (index >= run->count)
        {
            return;
        }
        m3Stage stage;
        run->describe(index, run->context, &stage);
        int32_t blocks = BlocksOf(&stage);
        int32_t block = (int32_t)(uint32_t)seen;
        if (block >= blocks)
        {
            Pause(); // every block is taken; the stage ends soon
            continue;
        }
        if (!TakeBlock(run, seen))
        {
            continue;
        }
        int32_t start = block * (stage.grain > 0 ? stage.grain : 1);
        int32_t end = start + (stage.grain > 0 ? stage.grain : 1);
        stage.fn(start, end < stage.itemCount ? end : stage.itemCount, stage.context);
        if (FinishBlock(run) == blocks)
        {
            ResetDone(run);
            StoreState(run, (long long)NextWithWork(run, index + 1) << 32);
        }
    }
}

static void JoinRange(int32_t start, int32_t end, void* context)
{
    (void)start;
    (void)end;
    JoinRun((StageRun*)context);
}

void m3RunStages(m3World* world, int32_t count, m3DescribeStage* describe, void* context,
                 int32_t items)
{
    if (world->enqueueTask == NULL || items < M3_STAGED_LEAST)
    {
        for (int32_t i = 0; i < count; ++i)
        {
            m3Stage stage;
            describe(i, context, &stage);
            if (stage.itemCount > 0)
            {
                stage.fn(0, stage.itemCount, stage.context);
            }
        }
        return;
    }
    StageRun run;
    run.describe = describe;
    run.context = context;
    run.count = count;
    run.done = 0;
    run.state = (long long)NextWithWork(&run, 0) << 32;
    TaskCall call = {JoinRange, &run};
    void* task = Enqueue(world, &call, M3_STAGE_RANGES, 1);
    JoinRun(&run);
    Finish(world, task);
}
