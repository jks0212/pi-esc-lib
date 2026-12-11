/*
 * pwm_50hz.c — PWM for an ESC that wants 50 Hz, from a 1 kHz control loop.
 *
 * A frame period makes frames start at least that long apart, however often
 * the loop calls apply: the calls that come too soon return 1 and send
 * nothing. Every analog protocol takes one. Arms the ESCs on 3 s of stop,
 * runs the motors at 5 % for 2 s, then stops. Take the propellers off.
 *
 *   make examples && sudo ./examples/bin/pwm_50hz
 */

#include <stdio.h>
#include <time.h>
#include "esc.h"

#define LOOP_HZ 1000        /* passes of the control loop a second */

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
    /* Before init: frames start at least 19.9 ms apart, so every 20th
     * pass of the loop sends one, 50 a second. (With 20 ms exactly it
     * would be every 21st: a frame starts a few us after its apply.) */
    esc_proto_set_frame_period_ns(19900000);
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_PWM, GPIO, 4);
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

    /* 2 s at 5 %: apply on every pass; the passes between frames
     * return 1. */
    esc_proto_set_all(esc, slow);
    for (int i = 0; i < 2 * LOOP_HZ; i++) {
        esc_proto_apply(esc);
        sleep_tick(&t);
    }

    EscProtoStats st;
    esc_proto_stats(esc, &st);
    printf("5 s at %d passes a second: %u frames sent, %u calls too soon\n",
           LOOP_HZ, st.sent, st.skipped);

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
