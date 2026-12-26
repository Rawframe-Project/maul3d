// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The host's threads of one step (src/parallel.h): they stay for the rounds that
// follow soon and leave before a long gap, and the rounds finish on any host, one
// that starts its threads late, has more of them than the machine has CPUs, or
// shares one thread between two worlds.

#define _POSIX_C_SOURCE 200809L // NOLINT(bugprone-reserved-identifier): nanosleep

#include "helpers.h"
#include "parallel.h"
#include "test_harness.h"
#include "world_internal.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

enum
{
    ITEMS = 500,
    MOST_THREADS = 96
};

static void SleepFor(long microseconds)
{
    struct timespec t = {0, microseconds * 1000};
    (void)nanosleep(&t, NULL); // hygiene: gives threads time to come; no result depends on it
}

// --- Hosts ----------------------------------------------------------------------

// Runs each range of a task on a thread of its own, as many as there are
// threads, and the ranges left over on the last.
typedef struct Threads
{
    int32_t count;
    long delay; // microseconds before a thread starts
    int32_t tasks;
    m3TaskFunction* task;
    void* context;
    int32_t ranges;
    pthread_t threads[MOST_THREADS];
} Threads;

typedef struct Job
{
    Threads* host;
    int32_t from;
    int32_t to;
} Job;

static Job s_jobs[MOST_THREADS];

static void* RunJob(void* arg)
{
    const Job* job = (const Job*)arg;
    if (job->host->delay > 0)
    {
        SleepFor(job->host->delay);
    }
    for (int32_t i = job->from; i < job->to; ++i)
    {
        job->host->task(i, i + 1, job->host->context);
    }
    return NULL;
}

static void* StartThreads(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                          void* taskContext, void* userContext)
{
    (void)minRange;
    Threads* host = (Threads*)userContext;
    host->tasks += 1;
    host->task = task;
    host->context = taskContext;
    host->ranges = itemCount;
    pthread_attr_t small; // of the stack: the web build has room for few large ones
    CHECK(pthread_attr_init(&small) == 0 && pthread_attr_setstacksize(&small, 256 * 1024) == 0,
          "a small stack");
    for (int32_t k = 0; k < host->count; ++k)
    {
        s_jobs[k] = (Job){host, k, k + 1 < host->count ? k + 1 : itemCount};
        CHECK(pthread_create(&host->threads[k], &small, RunJob, &s_jobs[k]) == 0, "a thread");
    }
    (void)pthread_attr_destroy(&small);
    return host;
}

static void JoinThreads(void* userTask, void* userContext)
{
    (void)userContext;
    const Threads* host = (const Threads*)userTask;
    for (int32_t k = 0; k < host->count; ++k)
    {
        (void)pthread_join(host->threads[k], NULL);
    }
}

static m3World* WorldOn(Threads* host)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.enqueueTask = StartThreads;
    def.finishTask = JoinThreads;
    def.userTaskContext = host;
    return NewWorld(&def);
}

// --- Rounds -----------------------------------------------------------------------

typedef struct Work
{
    int32_t done[ITEMS];  // how often each item ran
    int32_t early[ITEMS]; // whether it ran before a stage or a round it follows
    int32_t round;
    pthread_t stepping;
    long pause;
    int32_t elsewhere[ITEMS]; // whether another thread ran it
} Work;

static void Once(int32_t begin, int32_t end, void* context)
{
    Work* work = (Work*)context;
    for (int32_t i = begin; i < end; ++i)
    {
        work->early[i] += work->done[i] == work->round ? 0 : 1;
        work->done[i] += 1;
        work->elsewhere[i] += pthread_equal(pthread_self(), work->stepping) ? 0 : 1;
        if (work->pause > 0)
        {
            SleepFor(work->pause);
        }
    }
}

// The second stage, which reads what the first one wrote elsewhere.
static void Twice(int32_t begin, int32_t end, void* context)
{
    Work* work = (Work*)context;
    for (int32_t i = begin; i < end; ++i)
    {
        work->early[i] += work->done[ITEMS - 1 - i] == work->round + 1 ? 0 : 1;
    }
}

static void Describe(int32_t index, void* context, m3Stage* out)
{
    // The stages between have no work, as those of an empty color.
    *out = (m3Stage){index == 0 ? Once : Twice, context, index % 3 == 0 ? ITEMS : 0, 7};
}

static int32_t Sum(const int32_t* counts)
{
    int32_t sum = 0;
    for (int32_t i = 0; i < ITEMS; ++i)
    {
        sum += counts[i];
    }
    return sum;
}

// A call that takes so long that threads stay for any gap, and one that takes no
// time, in milliseconds.
static const double k_dear = 1.0e5;
static const double k_free = 1.0e-9;

// Runs rounds of both forms on a crew of a world that takes a call for so long.
// Returns how many items other threads ran in the last round.
static int32_t RunRounds(Threads* host, int32_t rounds, double call, long pause)
{
    m3World* world = WorldOn(host);
    world->crewHabits.call = call;
    for (int32_t i = 0; i < M3_CREW_ROUNDS; ++i)
    {
        world->crewHabits.gaps[i] = 1.0; // what the step before had
    }
    static Work work;
    memset(&work, 0, sizeof(work));
    work.stepping = pthread_self();
    work.pause = pause;
    m3Crew crew;
    m3GatherCrew(world, &crew);
    int32_t before = 0;
    for (int32_t r = 0; r < rounds; ++r)
    {
        work.round = r;
        before = Sum(work.elsewhere);
        if (r % 2 == 0)
        {
            m3RunTasks(world, Once, &work, ITEMS, 5);
        }
        else
        {
            m3RunStages(world, 4, Describe, &work, ITEMS);
        }
    }
    m3SendCrewHome(world);
    CHECK(Sum(work.done) == rounds * ITEMS && Sum(work.early) == 0,
          "every item runs once in every round, after the rounds and stages before it");
    m3DestroyWorld(world);
    return Sum(work.elsewhere) - before;
}

static void TestTheCrewStays(void)
{
    // More rounds than the task has ranges, so ranges that left would run out.
    Threads host = {.count = 3};
    CHECK(RunRounds(&host, 80, k_dear, 10) > 0, "the threads take part up to the last round");
    CHECK(host.tasks == 1, "and one task has called them for all");
}

// Where the calling thread was alone for longer than two calls take, the threads
// do not wait for it.
static void TestTheCrewLeavesBeforeAGap(void)
{
    Threads host = {.count = 3};
    (void)RunRounds(&host, 10, k_free, 0);
    CHECK(host.tasks == 10, "each round calls the threads again");
}

// Runs a task's ranges on the calling thread, inside the hook that starts them.
static void* RunInside(m3TaskFunction* task, int32_t itemCount, int32_t minRange, void* taskContext,
                       void* userContext)
{
    (void)minRange;
    *(int32_t*)userContext += 1;
    for (int32_t i = 0; i < itemCount; ++i)
    {
        task(i, i + 1, taskContext);
    }
    return NULL;
}

static void DoNothing(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

// A range on the thread that steps the world would wait for itself, so it does
// not wait at all.
static void TestRangesInsideTheHook(void)
{
    int32_t tasks = 0;
    m3WorldDef def = m3DefaultWorldDef();
    def.enqueueTask = RunInside;
    def.finishTask = DoNothing;
    def.userTaskContext = &tasks;
    m3World* world = NewWorld(&def);
    world->crewHabits.call = k_dear;
    Work work;
    memset(&work, 0, sizeof(work));
    work.stepping = pthread_self();
    m3Crew crew;
    m3GatherCrew(world, &crew);
    for (work.round = 0; work.round < 4; ++work.round)
    {
        m3RunTasks(world, Once, &work, ITEMS, 5);
    }
    m3SendCrewHome(world);
    CHECK(Sum(work.done) == 4 * ITEMS && Sum(work.elsewhere) == 0 && tasks == 1,
          "the rounds finish on the one thread");
    CHECK(world->crewHabits.call == k_dear, "and no thread's coming is learned");
    m3DestroyWorld(world);
}

// A step's gaps and its calls are what the next one goes by.
static void TestAStepTeachesTheNext(void)
{
    Threads host = {.count = 2};
    m3World* world = WorldOn(&host);
    Work work;
    memset(&work, 0, sizeof(work));
    m3Crew crew;
    m3GatherCrew(world, &crew);
    m3RunTasks(world, Once, &work, ITEMS, 5);
    SleepFor(3000);
    m3RunTasks(world, Once, &work, ITEMS, 5);
    m3SendCrewHome(world);
    CHECK(world->crewHabits.gaps[0] >= 3.0, "the gap after the first round is known");
    CHECK(world->crewHabits.call > 0.0, "and so is how long the threads took to come");
    m3GatherCrew(world, &crew);
    int32_t tasks = host.tasks;
    m3RunTasks(world, Once, &work, ITEMS, 5);
    m3RunTasks(world, Once, &work, ITEMS, 5);
    CHECK(host.tasks == tasks + 2, "the next step lets them go there");
    m3SendCrewHome(world);
    m3DestroyWorld(world);
}

static void TestManyRounds(void)
{
    Threads host = {.count = 4};
    (void)RunRounds(&host, 4000, k_dear, 0);
}

// The two items of a round, each with where it writes its round's number.
typedef struct Pair
{
    int32_t* to;
    int32_t round;
} Pair;

static void PutRound(int32_t begin, int32_t end, void* context)
{
    const Pair* pair = (const Pair*)context;
    for (int32_t i = begin; i < end; ++i)
    {
        pair->to[i] = pair->round;
    }
}

// Rounds so short that threads come as one closes and the next one opens: none
// may read the run while the next is written.
static void TestShortRounds(void)
{
    Threads host = {.count = 8};
    m3World* world = WorldOn(&host);
    world->crewHabits.call = k_dear;
    m3Crew crew;
    m3GatherCrew(world, &crew);
    int32_t wrong = 0;
    for (int32_t r = 0; r < 20000; ++r)
    {
        int32_t to[2] = {-1, -1};
        Pair pair = {to, r};
        m3RunTasks(world, PutRound, &pair, 2, 1);
        wrong += to[0] == r && to[1] == r ? 0 : 1;
    }
    m3SendCrewHome(world);
    m3DestroyWorld(world);
    CHECK(wrong == 0, "each short round is whole when it ends");
}

static void TestThreadsThatStartLate(void)
{
    Threads host = {.count = 2, .delay = 20000};
    (void)RunRounds(&host, 50, k_dear, 0);
}

static void TestMoreThreadsThanCpus(void)
{
    Threads host = {.count = 64};
    (void)RunRounds(&host, 200, k_dear, 0);
}

// A step that shares nothing asks for no thread, and one that did leaves no crew.
static void TestNoRoundsNoTask(void)
{
    Threads host = {.count = 2};
    m3World* world = WorldOn(&host);
    m3Crew crew;
    m3GatherCrew(world, &crew);
    m3SendCrewHome(world);
    CHECK(host.tasks == 0 && world->crew == NULL, "a step without rounds hands over nothing");
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success && world->crew == NULL,
          "and after a step no crew is left");
    m3DestroyWorld(world);
}

// --- Two worlds on one thread ---------------------------------------------------

// One thread runs the ranges of both worlds' tasks in the order they came.
typedef struct Queue
{
    pthread_mutex_t lock;
    pthread_cond_t changed;
    m3TaskFunction* task[2];
    void* context[2];
    int32_t ranges[2];
    bool finished[2];
    int32_t come;
    pthread_t thread;
} Queue;

static void* RunQueue(void* arg)
{
    Queue* queue = (Queue*)arg;
    for (int32_t k = 0; k < 2; ++k)
    {
        (void)pthread_mutex_lock(&queue->lock);
        while (queue->come <= k)
        {
            (void)pthread_cond_wait(&queue->changed, &queue->lock);
        }
        (void)pthread_mutex_unlock(&queue->lock);
        for (int32_t i = 0; i < queue->ranges[k]; ++i)
        {
            queue->task[k](i, i + 1, queue->context[k]);
        }
        (void)pthread_mutex_lock(&queue->lock);
        queue->finished[k] = true;
        (void)pthread_cond_broadcast(&queue->changed);
        (void)pthread_mutex_unlock(&queue->lock);
    }
    return NULL;
}

static void* PutInQueue(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                        void* taskContext, void* userContext)
{
    (void)minRange;
    Queue* queue = (Queue*)userContext;
    (void)pthread_mutex_lock(&queue->lock);
    int32_t k = queue->come;
    queue->task[k] = task;
    queue->context[k] = taskContext;
    queue->ranges[k] = itemCount;
    queue->come = k + 1;
    (void)pthread_cond_broadcast(&queue->changed);
    (void)pthread_mutex_unlock(&queue->lock);
    return &queue->finished[k];
}

static void WaitForQueue(void* userTask, void* userContext)
{
    const bool* finished = (const bool*)userTask;
    Queue* queue = (Queue*)userContext;
    (void)pthread_mutex_lock(&queue->lock);
    while (!*finished)
    {
        (void)pthread_cond_wait(&queue->changed, &queue->lock);
    }
    (void)pthread_mutex_unlock(&queue->lock);
}

typedef struct Stepper
{
    Queue* queue;
    Work work;
} Stepper;

static void* StepOnQueue(void* arg)
{
    Stepper* stepper = (Stepper*)arg;
    m3WorldDef def = m3DefaultWorldDef();
    def.enqueueTask = PutInQueue;
    def.finishTask = WaitForQueue;
    def.userTaskContext = stepper->queue;
    m3World* world = NewWorld(&def);
    world->crewHabits.call = k_dear; // the queue has room for one task a world
    stepper->work.stepping = pthread_self();
    m3Crew crew;
    m3GatherCrew(world, &crew);
    for (int32_t r = 0; r < 300; ++r)
    {
        stepper->work.round = r;
        m3RunTasks(world, Once, &stepper->work, ITEMS, 5);
    }
    m3SendCrewHome(world);
    m3DestroyWorld(world);
    return NULL;
}

// The thread stays with the world that came first, and the other one's step
// does without it.
static void TestTwoWorldsOnOneThread(void)
{
    static Queue queue;
    static Stepper steppers[2];
    memset(&queue, 0, sizeof(queue));
    memset(steppers, 0, sizeof(steppers));
    (void)pthread_mutex_init(&queue.lock, NULL);
    (void)pthread_cond_init(&queue.changed, NULL);
    CHECK(pthread_create(&queue.thread, NULL, RunQueue, &queue) == 0, "the pool's thread");
    pthread_t threads[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        steppers[k].queue = &queue;
        CHECK(pthread_create(&threads[k], NULL, StepOnQueue, &steppers[k]) == 0, "a world's");
    }
    for (int32_t k = 0; k < 2; ++k)
    {
        (void)pthread_join(threads[k], NULL);
        CHECK(Sum(steppers[k].work.done) == 300 * ITEMS && Sum(steppers[k].work.early) == 0,
              "both worlds finish their rounds");
    }
    (void)pthread_join(queue.thread, NULL);
    (void)pthread_cond_destroy(&queue.changed);
    (void)pthread_mutex_destroy(&queue.lock);
}

int main(void)
{
    TestTheCrewStays();
    TestTheCrewLeavesBeforeAGap();
    TestAStepTeachesTheNext();
    TestRangesInsideTheHook();
    TestManyRounds();
    TestShortRounds();
    TestThreadsThatStartLate();
    TestMoreThreadsThanCpus();
    TestNoRoundsNoTask();
    TestTwoWorldsOnOneThread();
    if (s_failures == 0)
    {
        printf("test_crew: all green\n");
        return 0;
    }
    return 1;
}
