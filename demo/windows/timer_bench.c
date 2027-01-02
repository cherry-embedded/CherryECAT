/*
 * Copyright (c) 2026, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <windows.h>
#include "ec_master.h"

#define SAMPLES 3000

static uint64_t stamps[SAMPLES + 1];
static uint64_t errors[SAMPLES];
static unsigned count;

static void sample(void *arg)
{
    if (count <= SAMPLES) {
        stamps[count++] = ec_timestamp_get_time_ns();
        if (count == SAMPLES + 1)
            SetEvent(arg);
    }
}

static int compare(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv)
{
    char *end;
    unsigned long us = argc == 2 ? strtoul(argv[1], &end, 10) : 0;
    if (us < 125 || us > 10000 || *end) {
        fprintf(stderr, "Usage: timer_bench.exe <period_us: 125..10000>\n");
        return 1;
    }
    HANDLE done = CreateEvent(NULL, TRUE, FALSE, NULL);
    if (!done)
        return 1;
    ec_timestamp_init();
    ec_htimer_start(us, sample, done);
    DWORD ret = WaitForSingleObject(done, 5000 + 2 * us * SAMPLES / 1000);
    ec_htimer_stop();
    CloseHandle(done);
    if (ret != WAIT_OBJECT_0)
        return 1;

    uint64_t target = us * 1000ULL;
    unsigned late = 0;
    for (unsigned i = 0; i < SAMPLES; i++) {
        uint64_t delta = stamps[i + 1] - stamps[i];
        errors[i] = delta > target ? delta - target : target - delta;
        if (delta >= target * 3 / 2)
            late++;
    }
    qsort(errors, SAMPLES, sizeof(errors[0]), compare);
    printf("%lu us, %u intervals, absolute error (us): median %.2f, p99 %.2f, max %.2f, intervals >= 1.5 periods: %u\n",
           us, SAMPLES, errors[SAMPLES / 2] / 1000.0, errors[SAMPLES * 99 / 100 - 1] / 1000.0,
           errors[SAMPLES - 1] / 1000.0, late);
    return 0;
}
