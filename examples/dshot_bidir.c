/*
 * dshot_bidir.c — bidirectional DShot: every frame goes out inverted, and
 * each ESC answers it with its motor's eRPM.
 *
 * Arms the ESCs on 3 s of stop, runs the motors at 5 % for 3 s and prints
 * their rpm once a second. Take the propellers off. Needs ESC firmware with
 * bidirectional DShot (Bluejay, BLHeli_32, AM32; not BLHeli_S),
 * /dev/dma_buffer (pi-dma-buffer) and a free DMA channel. DShot300 and the
 * other speeds work the same.
 *
 *   make examples && sudo ./examples/bin/dshot_bidir
 */

#include <stdio.h>
#include <time.h>
#include "esc.h"

#define LOOP_HZ    2000     /* frames a second */
#define POLE_PAIRS 7        /* a 14-pole motor: rpm = eRPM / 7 */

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

static void print_rpm(const EscProtoCtx *esc)
{
    for (int m = 0; m < 4; m++) {
        EscTelemetry tl;
        esc_proto_telemetry(esc, m, &tl);
        if (tl.valid)
            printf("  M%d %6u rpm", m + 1, tl.erpm / POLE_PAIRS);
        else
            printf("  M%d   no reply", m + 1);
    }
    printf("\n");
}

int main(void)
{
    esc_proto_set_bidir(true);              /* before init */
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);
    if (!esc) return 1;                     /* init has printed why */

    int lo = esc_proto_min_value(esc), hi = esc_proto_max_value(esc);
    int slow = lo + (hi - lo) / 20;         /* 5 % */

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    /* 3 s of stop: the ESCs arm. */
    for (int i = 0; i < 3 * LOOP_HZ; i++) {
        esc_proto_arm(esc);
        sleep_tick(&t);
    }

    /* 3 s at 5 %. Each apply also reads the replies to the frame before. */
    esc_proto_set_all(esc, slow);
    for (int i = 0; i < 3 * LOOP_HZ; i++) {
        esc_proto_apply(esc);
        if (i % LOOP_HZ == LOOP_HZ - 1)
            print_rpm(esc);
        sleep_tick(&t);
    }

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
