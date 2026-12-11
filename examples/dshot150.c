/*
 * dshot150.c — DShot150: a 16-bit frame at 150 kbit/s, 106.7 us long.
 *
 * Arms the ESCs on 3 s of stop, runs the motors at 5 % for 2 s, then stops.
 * Take the propellers off. Plain DShot needs nothing but root. BLHeli_S takes
 * DShot150; Bluejay takes DShot300 and DShot600 only.
 *
 *   make examples && sudo ./examples/bin/dshot150
 */

#include <stdio.h>
#include <time.h>
#include "esc.h"

#define LOOP_HZ 2000        /* frames a second */

/* Motors 1-4: any of GPIO 8-25. */
static const int GPIO[] = { 17, 12, 23, 13 };

/* Sleep until the next tick, LOOP_HZ ticks a second. */
static void sleep_tick(struct timespec *t)
{
    t->tv_nsec += 1000000000L / LOOP_HZ;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec++;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, t, NULL);
}

int main(void)
{
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT150, GPIO, 4);
    if (!esc) return 1;                     /* init has printed why */

    /* DShot throttle, 48-2047, and 0 for stop. */
    int lo = esc_proto_min_value(esc), hi = esc_proto_max_value(esc);
    int slow = lo + (hi - lo) / 20;         /* 5 % */
    printf("DShot150: %d-%d, running at %d\n", lo, hi, slow);

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    /* 3 s of stop: the ESCs arm. */
    for (int i = 0; i < 3 * LOOP_HZ; i++) {
        esc_proto_arm(esc);
        sleep_tick(&t);
    }

    /* 2 s at 5 %: set the values (esc_proto_set() for one motor), then
     * one frame a tick. */
    esc_proto_set_all(esc, slow);
    for (int i = 0; i < 2 * LOOP_HZ; i++) {
        esc_proto_apply(esc);
        sleep_tick(&t);
    }

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
