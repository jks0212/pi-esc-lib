/*
 * dshot_command.c — DShot commands: the motors beep one after another, motor
 * 1 first, so you can tell which ESC is which.
 *
 * An ESC takes a command only with its motor stopped, and most only after the
 * same command several times in a row: here 10 frames 1 ms apart, as
 * Betaflight sends. Commands 1-5 are beeps, each its own tone. The others
 * change settings (spin direction, 3D, saving them), and what each does is
 * the firmware's: see esc.h. The motors do not turn.
 *
 *   make examples && sudo ./examples/bin/dshot_command
 */

#include <stdio.h>
#include <time.h>
#include "esc.h"

#define LOOP_HZ 1000        /* one frame a millisecond */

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
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);
    if (!esc) return 1;                     /* init has printed why */

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    /* 3 s of stop: the ESCs arm. */
    for (int i = 0; i < 3 * LOOP_HZ; i++) {
        esc_proto_arm(esc);
        sleep_tick(&t);
    }

    for (int m = 0; m < 4; m++) {
        printf("motor %d: beep %d\n", m + 1, m + 1);

        /* Command m + 1 (a beep) to motor m alone; -1 would be every motor. */
        for (int i = 0; i < 10; i++) {
            esc_proto_command(esc, m, m + 1);
            sleep_tick(&t);
        }

        /* 1 s of stop while it beeps. */
        for (int i = 0; i < LOOP_HZ; i++) {
            esc_proto_stop(esc);
            sleep_tick(&t);
        }
    }

    /* 50 ms of stop, then the pins go low. */
    esc_proto_deinit(esc);
    return 0;
}
