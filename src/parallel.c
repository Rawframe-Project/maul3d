// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The task dispatch: the host's hooks run in the host's floating-point
// environment, and every range they run enters the library's.

#include "parallel.h"

#include "fpenv.h"

#include <string.h>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

typedef struct TaskRange
{
    const m3TaskCall* call;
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
    TaskRange range = {(const m3TaskCall*)context, start, end};
    m3FloatEnvRun(RunRange, &range);
}

// How many ranges the crew's task offers the host: each one that the host runs
// is one more thread of the crew.
enum
{
    M3_CREW_RANGES = 64
};

// How often a thread looks before it offers its CPU to others.
#define M3_SPINS 1000

// Threads stay for a gap that was no longer than two calls in the step before.
// A gap that turns out twice as long as that sends them home. Measured on x86 and
// on a Mac (docs/internals/performance.md): one call saves little processor time
// more, and to stay for every gap costs up to half as much again.
#define STAY_CALLS 2.0
#define PATIENCE   2.0

// The hooks are host code: they run in the host's environment, each
// through a helper whose body is only that call.
static M3_NOINLINE void* Enqueue(const m3World* world, m3TaskCall* call)
{
    m3FloatHost host = m3FloatHostEnter();
    void* task =
        world->enqueueTask(RunInEnvironment, M3_CREW_RANGES, 1, call, world->userTaskContext);
    m3FloatHostLeave(host);
    return task;
}

static M3_NOINLINE void Finish(const m3World* world, void* task)
{
    m3FloatHost host = m3FloatHostEnter();
    world->finishTask(task, world->userTaskContext);
    m3FloatHostLeave(host);
}

// --- Staged runs ---------------------------------------------------------------

static long long LoadState(m3StageRun* run)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange64(&run->state, 0, 0);
#else
    return __atomic_load_n(&run->state, __ATOMIC_ACQUIRE);
#endif
}

static void StoreState(m3StageRun* run, long long value)
{
#if defined(_MSC_VER)
    (void)_InterlockedExchange64(&run->state, value);
#else
    __atomic_store_n(&run->state, value, __ATOMIC_RELEASE);
#endif
}

M3_NODISCARD static bool TakeBlock(m3StageRun* run, long long seen)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange64(&run->state, seen + 1, seen) == seen;
#else
    return __atomic_compare_exchange_n(&run->state, &seen, seen + 1, false, __ATOMIC_ACQ_REL,
                                       __ATOMIC_ACQUIRE);
#endif
}

static long Look(volatile long* value)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange(value, 0, 0);
#else
    return __atomic_load_n(value, __ATOMIC_SEQ_CST);
#endif
}

static void Put(volatile long* value, long now)
{
#if defined(_MSC_VER)
    (void)_InterlockedExchange(value, now);
#else
    __atomic_store_n(value, now, __ATOMIC_SEQ_CST);
#endif
}

// Adds by and returns the sum.
static long Count(volatile long* value, long by)
{
#if defined(_MSC_VER)
    return _InterlockedExchangeAdd(value, by) + by;
#else
    return __atomic_add_fetch(value, by, __ATOMIC_SEQ_CST);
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

// Waits for another thread, which is at work and done soon. After a while the
// thread offers its CPU to others: with more threads than CPUs, the one it waits
// for may need it.
static void Wait(int32_t* waited)
{
    if (*waited < M3_SPINS)
    {
        *waited += 1;
        Pause();
        return;
    }
    m3YieldThread();
}

static int32_t BlocksOf(const m3Stage* stage)
{
    int32_t grain = stage->grain > 0 ? stage->grain : 1;
    return stage->itemCount > 0 ? (stage->itemCount + grain - 1) / grain : 0;
}

// The first stage at or after index that has work, or count.
static int32_t NextWithWork(const m3StageRun* run, int32_t index)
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

// Takes and runs blocks, to the end of every stage or until none is left.
static void JoinRun(m3StageRun* run, bool toTheEnd)
{
    int32_t waited = 0;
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
            // Every block is taken, and the stage ends soon. After the last one
            // nothing follows, so only the thread that needs its end waits.
            if (index + 1 == run->count && !toTheEnd)
            {
                return;
            }
            Wait(&waited);
            continue;
        }
        if (!TakeBlock(run, seen))
        {
            continue;
        }
        waited = 0;
#if !defined(NDEBUG)
        block = blocks - 1 - block; // no result may depend on the order
#endif
        int32_t start = block * (stage.grain > 0 ? stage.grain : 1);
        int32_t end = start + (stage.grain > 0 ? stage.grain : 1);
        stage.fn(start, end < stage.itemCount ? end : stage.itemCount, stage.context);
        if (Count(&run->done, 1) == blocks)
        {
            Put(&run->done, 0);
            StoreState(run, (long long)NextWithWork(run, index + 1) << 32);
        }
    }
}

// --- The crew ------------------------------------------------------------------

// How long a call takes before one has been measured, and the most that is
// believed of one: a thread that the system held up says little of the next.
static const double k_callGuess = 0.05;
static const double k_callMost = 0.5;

// Whether a range that waits has waited longer than any gap that threads stay
// for. The clock is asked only by one that no longer spins.
M3_NODISCARD static bool WaitsInVain(const m3Crew* crew, int32_t waited, double* since)
{
    if (waited < M3_SPINS)
    {
        return false;
    }
    double now = m3NowMs();
    *since = *since == 0.0 ? now : *since;
    return now - *since > PATIENCE * crew->stay;
}

// What a range of the crew's task does. The host may run ranges on the thread
// that steps the world, inside a hook: such a range helps and leaves, as it
// would wait for itself.
static void StayRange(int32_t start, int32_t end, void* context)
{
    (void)start;
    (void)end;
    m3Crew* crew = (m3Crew*)context;
    bool stepping = crew->stepping == m3ThisThread();
    if (!stepping && Count(&crew->arrived, 1) == 1)
    {
        crew->firstAfter = m3NowMs() - crew->calledAt;
    }
    long seen = 0; // the last round this range took part in
    int32_t waited = 0;
    double since = 0.0;
    while (Look(&crew->home) == 0)
    {
        long round = Look(&crew->round);
        if ((round & 1) == 0 || round == seen)
        {
            if (stepping)
            {
                return;
            }
            Wait(&waited);
            if (WaitsInVain(crew, waited, &since))
            {
                Put(&crew->home, 1);
            }
            continue;
        }
        // Counted in first, and only then sure that the round is still open:
        // the thread that opened it closes it first and then waits for the
        // count. So one of the two sees the other.
        (void)Count(&crew->inside, 1);
        if (Look(&crew->round) == round)
        {
            JoinRun(&crew->run, false);
        }
        (void)Count(&crew->inside, -1);
        seen = round;
        waited = 0;
        since = 0.0;
    }
}

// Calls the host's threads to the open round.
static void CallCrew(m3World* world, m3Crew* crew)
{
    crew->called = true;
    crew->arrived = 0;
    crew->home = 0;
    crew->calledAt = m3NowMs();
    crew->task = Enqueue(world, &crew->call);
    crew->hookTook = m3NowMs() - crew->calledAt;
}

// Has the host take its threads back, and learns how long they took to come.
static void DismissCrew(m3World* world, m3Crew* crew)
{
    Put(&crew->home, 1);
    Finish(world, crew->task);
    crew->called = false;
    if (crew->arrived > 0)
    {
        // The calling thread loses the hook's time, and then works alone until
        // the first thread comes.
        double* call = &world->crewHabits.call;
        double took = crew->hookTook + crew->firstAfter;
        took = took < k_callMost ? took : k_callMost;
        *call = *call == 0.0 ? took : *call + 0.125 * (took - *call);
    }
}

// Runs the stages with the crew. Threads that would wait long for the next round
// go at once, by what the step before was like.
static void RunRound(m3World* world, int32_t count, m3DescribeStage* describe, void* context)
{
    m3Crew* crew = world->crew;
    M3_ASSERT(crew != NULL && (crew->round & 1) == 0); // within a step, one round at a time
    double* gaps = world->crewHabits.gaps;
    int32_t place = (int32_t)(crew->round / 2);
    if (place > 0 && place <= M3_CREW_ROUNDS)
    {
        gaps[place - 1] = m3NowMs() - crew->closedAt;
    }
    if (crew->called && Look(&crew->home) != 0)
    {
        DismissCrew(world, crew);
    }
    m3StageRun* run = &crew->run;
    run->describe = describe;
    run->context = context;
    run->count = count;
    run->done = 0;
    StoreState(run, (long long)NextWithWork(run, 0) << 32);
    (void)Count(&crew->round, 1);
    if (!crew->called)
    {
        CallCrew(world, crew);
    }
    JoinRun(run, true);
    (void)Count(&crew->round, 1);
    if (place < M3_CREW_ROUNDS && gaps[place] > crew->stay)
    {
        Put(&crew->home, 1);
    }
    int32_t waited = 0;
    while (Look(&crew->inside) != 0)
    {
        Wait(&waited);
    }
    crew->closedAt = m3NowMs();
}

void m3GatherCrew(m3World* world, m3Crew* crew)
{
    memset(crew, 0, sizeof(*crew));
    crew->call = (m3TaskCall){StayRange, crew};
    crew->stepping = m3ThisThread();
    double call = world->crewHabits.call;
    crew->stay = STAY_CALLS * (call > 0.0 ? call : k_callGuess);
    world->crew = crew;
}

void m3SendCrewHome(m3World* world)
{
    m3Crew* crew = world->crew;
    if (crew != NULL && crew->called)
    {
        DismissCrew(world, crew);
    }
    world->crew = NULL;
}

static void DescribeOne(int32_t index, void* context, m3Stage* out)
{
    (void)index;
    *out = *(const m3Stage*)context;
}

void m3RunTasks(m3World* world, m3TaskFunction* fn, void* ctx, int32_t itemCount, int32_t minRange)
{
#if defined(NDEBUG)
    int32_t share = itemCount / M3_TASK_BLOCKS;
    int32_t grain = share > minRange ? share : minRange;
#else
    (void)minRange;
    int32_t grain = 1; // no result may depend on the split
#endif
    m3Stage stage = {fn, ctx, itemCount, grain};
    RunRound(world, 1, DescribeOne, &stage);
}

void m3RunStages(m3World* world, int32_t count, m3DescribeStage* describe, void* context,
                 int32_t items)
{
    if (world->enqueueTask != NULL && items >= M3_STAGED_LEAST)
    {
        RunRound(world, count, describe, context);
        return;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        m3Stage stage;
        describe(i, context, &stage);
        if (stage.itemCount > 0)
        {
            stage.fn(0, stage.itemCount, stage.context);
        }
    }
}
