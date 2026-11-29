// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The benchmark: times the scenes of scenes.c and prints the timings.
// Wall time is not repeatable on shared machines, so this is never a
// check; the scenes' world hashes are checked by test/test_bench.c.
//
//   maul3d_bench [steps]   steps per scene, 300 by default

#include "bench_clock.h"
#include "scenes.h"

#include <stdio.h>
#include <stdlib.h>

static double NowMs(void)
{
    return 1000.0 * BenchSeconds();
}

static void Report(const char* name, int32_t steps, double ms)
{
    printf("M3_BENCH %-10s steps=%d totalMs=%9.2f perStepMs=%7.4f\n", name, steps, ms,
           ms / (double)steps);
}

int main(int argc, char** argv)
{
    int32_t steps = 300;
    if (argc > 1 && atoi(argv[1]) > 0)
    {
        steps = atoi(argv[1]);
    }
    static const char* const names[BENCH_SCENE_COUNT] = {
        "pyramid", "hulljam", "meshfield", "meshgrand", "jointrig", "vehiclerig", "ragdolls"};
    double ms = 0.0;
    for (int32_t scene = 0; scene < BENCH_SCENE_COUNT; ++scene)
    {
        BenchStepScene((BenchScene)scene, steps, NowMs, &ms);
        Report(names[scene], steps, ms);
    }
    BenchVoxfort(steps, NowMs, &ms);
    Report("voxfort", steps, ms);

    // The city block needs its three phases: twice the base step count.
    double phases[3];
    BenchCityblock(2 * steps, NowMs, phases);
    Report("cityblock", 2 * steps, phases[0] + phases[1] + phases[2]);
    printf("M3_BENCH cityblock.phases settleMs=%9.2f stormMs=%9.2f aftermathMs=%9.2f\n", phases[0],
           phases[1], phases[2]);

    BenchRollback rollback = BenchRollback5k(steps, NowMs);
    printf("M3_BENCH scale5k.rollback bytes=%lld snapshotMs=%.2f restoreMs=%.2f\n",
           (long long)rollback.bytes, rollback.snapshotMs, rollback.restoreMs);

    BenchSmoke10k(steps / 2, NowMs, &ms);
    Report("smoke10k", steps / 2, ms);

    BenchSoftfield(steps, NowMs, &ms);
    Report("softfield", steps, ms);
    return 0;
}
