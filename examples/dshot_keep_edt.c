/*
 * dshot_keep_edt.c — EDT kept on from a control loop, which cannot sleep.
 *
 * ESCs drop EDT at power-off and at a signal loss, and Bluejay drops it
 * whenever its motor stops. With esc_proto_keep_edt() on, the loop's own
 * apply calls turn it back on once the motors have been stopped for about 2
 * s: no sleeping and no other call. apply returns 2 for the 10 ms or so that
 * takes. This loop runs 4 s stopped (the ESCs arm and EDT comes on), 3 s at 5
 * % and 5 s stopped (EDT goes, then comes back), and prints each motor's
 * temperature and the age of its last EDT frame once a second. Take the
 * propellers off.
 *
 *   make examples && sudo ./examples/bin/dshot_keep_edt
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

static void print_edt(const EscProtoCtx *esc, int second)
{
    printf("%2d s", second);
    for (int m = 0; m < 4; m++) {
        EscTelemetry tl;
        esc_proto_telemetry(esc, m, &tl);
        printf("  M%d %3d C (%.1f s ago)", m + 1, tl.temperature_c,
               (double)tl.edt_age_frames / LOOP_HZ);
    }
    printf("\n");
}

int main(void)
{
    esc_proto_set_bidir(true);              /* before init */
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);
    if (!esc) return 1;                     /* init has printed why */
    esc_proto_keep_edt(esc, true);

    int lo = esc_proto_min_value(esc), hi = esc_proto_max_value(esc);
    int slow = lo + (hi - lo) / 20;         /* 5 % */

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    for (int i = 0; i < 12 * LOOP_HZ; i++) {
        /* 0 = stop, the first 4 s also arm the ESCs; 4-7 s at 5 %. */
        int spin = i >= 4 * LOOP_HZ && i < 7 * LOOP_HZ;
        esc_proto_set_all(esc, spin ? slow : 0);
        esc_proto_apply(esc);               /* 2 while EDT is being turned on */
        if (i % LOOP_HZ == LOOP_HZ - 1)
            print_edt(esc, i / LOOP_HZ + 1);
        sleep_tick(&t);
    }

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
