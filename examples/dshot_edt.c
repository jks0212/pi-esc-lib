/*
 * dshot_edt.c — Extended DShot Telemetry (EDT): the ESCs put temperature,
 * stress and status into the replies of bidirectional DShot.
 *
 * Arms the ESCs on 3 s of stop, turns EDT on, prints what has come once a
 * second for 5 s, then turns EDT off. The motors do not turn. Which values
 * come is the firmware's: Bluejay sends temperature, stress and status, AM32
 * temperature, voltage and current; -1 = none yet. esc_proto_edt() sleeps up
 * to about 110 ms: for a real-time loop see dshot_keep_edt.c.
 *
 *   make examples && sudo ./examples/bin/dshot_edt
 */

#include <stdio.h>
#include <time.h>
#include "esc.h"

#define LOOP_HZ 1000        /* frames a second */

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

static void print_edt(const EscProtoCtx *esc)
{
    for (int m = 0; m < 4; m++) {
        EscTelemetry tl;
        esc_proto_telemetry(esc, m, &tl);
        printf("  M%d  %d C  stress %d  status %d\n",
               m + 1, tl.temperature_c, tl.stress, tl.status);
    }
}

int main(void)
{
    esc_proto_set_bidir(true);              /* before init */
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);
    if (!esc) return 1;                     /* init has printed why */

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    /* 3 s of stop: the ESCs arm. */
    for (int i = 0; i < 3 * LOOP_HZ; i++) {
        esc_proto_arm(esc);
        sleep_tick(&t);
    }

    /* Command 13 ten times, then stop frames until every ESC answers. */
    int answered = esc_proto_edt(esc, true);
    printf("EDT on: %d of 4 ESCs answered\n", answered);
    clock_gettime(CLOCK_MONOTONIC, &t);     /* it slept: tick from now */

    /* 5 s of stop. Each stop also reads the replies to the frame before. */
    for (int i = 0; i < 5 * LOOP_HZ; i++) {
        esc_proto_stop(esc);
        if (i % LOOP_HZ == LOOP_HZ - 1)
            print_edt(esc);
        sleep_tick(&t);
    }

    esc_proto_edt(esc, false);

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
