/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/*
 * esc_test.c — bench test for every protocol of the ESC library (esc.h)
 *
 * Drives the motors through the esc_proto_* interface at a fixed rate and
 * prints, once a second, how long an apply takes and how many frames were
 * skipped. -l reads the pins back, -k times analog frames without pins, and
 * -p all runs the chosen test on every protocol in turn.
 *
 * Build  : make
 * Run    : sudo ./esc_test [options] <gpio> [<gpio> ...]     (GPIO 8-25)
 *
 *   -p <protocol|all>  dshot150 dshot300 dshot600 dshot1200 pwm oneshot125
 *                      oneshot42 multishot, or all of them in turn
 *                      (default dshot300)
 *   -r <hz>            apply calls per second (default: DShot 4000, PWM 400,
 *                      OneShot125 2000, OneShot42 8000, MultiShot 16000)
 *   -t <value>         after arming: DShot 0 or 48-2047, analog a pulse width
 *                      in us (PWM 1000-2000, OneShot125 125-250 ...), 0 = stop
 *                      (default 0)
 *   -a <sec>           stop time before -t takes effect (default 3)
 *   -d <sec>           stop after this long (default: until Ctrl-C; with
 *                      -p all, 2 s a protocol)
 *   -y                 dry run: the SMI runs, the pins are not switched
 *   -s <ns>            analog: the step to aim for (default per protocol)
 *   -c <ch>            DMA channel (default 10)
 *   -b                 bidirectional DShot: print every motor's eRPM and
 *                      answer rate once a second
 *   -e                 with -b: turn Extended DShot Telemetry on once the
 *                      stop time (-a) is over, and print every motor's EDT
 *                      values once a second
 *   -E                 with -b: keep EDT on from the apply calls
 *                      (esc_proto_keep_edt), print its values once a second
 *   -w <us>            bidirectional: wait up to this long for the cycle
 *                      before instead of skipping the frame (default 0)
 *   -l                 loopback check, then exit: read the pins back while
 *                      test frames go out. DShot frames carry a bad checksum
 *                      and analog pulses are shorter than stop, so an ESC on
 *                      the line does not spin. A read takes 150-250 ns, too
 *                      slow for DShot1200, which gets no verdict.
 *   -k                 analog timing check, then exit: random widths over the
 *                      whole range with the pins left alone (implies -y). A
 *                      frame's SMI ACTIVE time bounds how much any pulse in it
 *                      was stretched.
 *   -n <frames>        frames for -k (default 2000)
 *
 * Built with NO_DRIVE (make NO_DRIVE=1), for a board whose SMI pins drive
 * motors: always a dry run, and no -l.
 *
 * First run on a board:   sudo ./esc_test -p all -y 12 13
 * Pins without a scope:   sudo ./esc_test -p all -l 12 13
 * Analog under load:      sudo ./esc_test -p multishot -k -n 100000 12 13
 * Motor (propellers off): sudo ./esc_test -p oneshot125 -t 150 12
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include "esc.h"
#include "dshot.h"
#include "analog.h"
#include "smi_hw.h"

#define DSHOT_MIN_IDLE_NS   20000LL     /* gap an ESC needs between DShot frames */
#define ANALOG_MIN_IDLE_NS  5000LL      /* low time it needs between pulses */
#define RT_PRIORITY         80
#define LB_MAX_SAMPLES      65536
#define LB_TRIES            5
#define LB_BITS             16
#define LB_UNC_READS        3.0         /* an edge is known to two reads; more, one was held up */
#define LB_SLACK_NS         50.0
#define STRETCH_LIMIT_NS    1000.0
#define ALL_RUN_S           2.0

static const int s_default_hz[ESC_PROTO_COUNT] = {
    [ESC_PROTO_DSHOT150]   = 4000,
    [ESC_PROTO_DSHOT300]   = 4000,
    [ESC_PROTO_DSHOT600]   = 4000,
    [ESC_PROTO_DSHOT1200]  = 4000,
    [ESC_PROTO_PWM]        = 400,
    [ESC_PROTO_ONESHOT125] = 2000,
    [ESC_PROTO_ONESHOT42]  = 8000,
    [ESC_PROTO_MULTISHOT]  = 16000,
};

static volatile sig_atomic_t s_stop = 0;

static void on_signal(int sig) { (void)sig; s_stop = 1; }

static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static void sleep_until(int64_t t_ns)
{
    struct timespec t = { .tv_sec  = (time_t)(t_ns / 1000000000LL),
                          .tv_nsec = (long)(t_ns % 1000000000LL) };
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, NULL) != 0 && !s_stop)
        ;
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x < y) ? -1 : (x > y);
}

/* =========================================================================
 * DShot loopback: the GPIO level register shows a pin's state whatever
 * function drives it, so a frame can be read back while the SMI puts it out.
 * The read loop samples every 50-250 ns: enough to tell a 0 from a 1 by its
 * high time and to see a missing, extra or misplaced pulse, not to measure
 * jitter.
 * ========================================================================= */
typedef struct {
    int      ok, pulses, idle_high;
    uint16_t got;
    double   t0h_ns, t1h_ns, bit_ns;
} LbPin;

static uint32_t s_lb[LB_MAX_SAMPLES];

static uint16_t bad_checksum(uint16_t frame)
{
    uint16_t packet = frame >> 4;
    int ok = ((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F) == (frame & 0x0F);
    return ok ? (uint16_t)(frame ^ 1u) : frame;
}

static int lb_dshot_once(const int *gpios, int count, const uint16_t *frames,
                         const DshotInfo *info, LbPin *res, double *sample_ns)
{
    int64_t span = (int64_t)info->frame_ns + 30000;

    while (dshot_busy())
        ;
    if (dshot_send_raw(frames) != 0) return -1;

    int64_t t0 = now_ns(), t1 = t0;
    int     n  = 0;
    while (n < LB_MAX_SAMPLES) {
        s_lb[n++] = dshot_read_pins();
        if ((n & 15) == 0) {
            t1 = now_ns();
            if (t1 - t0 > span) break;
        }
    }
    t1 = now_ns();
    double dt  = (double)(t1 - t0) / n;
    double thr = (info->t0h_ns + info->t1h_ns) / 2.0;
    *sample_ns = dt;

    for (int m = 0; m < count; m++) {
        uint32_t mask = 1u << gpios[m];
        int rise[LB_BITS], fall[LB_BITS], np = 0;

        for (int i = 0; i < n; ) {
            if (!(s_lb[i] & mask)) { i++; continue; }
            int s = i;
            while (i < n && (s_lb[i] & mask)) i++;
            if (np < LB_BITS) { rise[np] = s; fall[np] = i; }
            np++;
        }

        LbPin *r = &res[m];
        memset(r, 0, sizeof(*r));
        r->pulses    = np;
        r->idle_high = (s_lb[n - 1] & mask) != 0;
        if (np != LB_BITS) continue;

        /* Sampling starts just after START, so the first rising edge is
         * usually already gone. Place it one bit before the second. */
        double bit_samples = (double)(rise[LB_BITS - 1] - rise[1]) / (LB_BITS - 2);
        double first_rise  = (rise[0] > 0) ? rise[0] : rise[1] - bit_samples;
        double sum0 = 0, sum1 = 0;
        int    n0 = 0, n1 = 0;
        for (int k = 0; k < LB_BITS; k++) {
            double high = (fall[k] - (k == 0 ? first_rise : rise[k])) * dt;
            int    bit  = high > thr;
            r->got = (uint16_t)((r->got << 1) | bit);
            if (bit) { sum1 += high; n1++; } else { sum0 += high; n0++; }
        }
        r->t0h_ns = n0 ? sum0 / n0 : 0;
        r->t1h_ns = n1 ? sum1 / n1 : 0;
        r->bit_ns = bit_samples * dt;
        r->ok     = (r->got == frames[m]) && !r->idle_high;
    }
    return 0;
}

/* Two frame sets, the second the complement of the first, so every bit of
 * every pin goes out as both a 0 and a 1. Returns 0 pass, 1 fail, 3 no
 * verdict: the reads come too far apart to keep the pulses apart. */
static int lb_dshot(const int *gpios, int count)
{
    static const uint16_t pat[4] = { 0xA5C0, 0x3C96, 0x0FF0, 0x9669 };
    DshotInfo info;
    int all_ok = 1;

    dshot_get_info(&info);
    printf("loopback: reading GPIO levels back while frames go out "
           "(expect T0H %u ns, T1H %u ns, bit %u ns)\n",
           (unsigned)info.t0h_ns, (unsigned)info.t1h_ns, (unsigned)info.bit_ns);

    {
        uint16_t frames[ESC_MAX_MOTORS];
        LbPin    res[ESC_MAX_MOTORS];
        double   dt = 0;
        for (int m = 0; m < count; m++) frames[m] = bad_checksum(pat[m % 4]);
        if (lb_dshot_once(gpios, count, frames, &info, res, &dt) < 0) return -1;
        double low_ns = (double)info.bit_ns - info.t1h_ns;
        if (low_ns < 1.5 * dt) {
            printf("  ! a read every %.0f ns cannot keep apart pulses %.0f ns apart: "
                   "no verdict (a slower speed checks the same frames)\n", dt, low_ns);
            return 3;
        }
    }

    for (int set = 0; set < 2; set++) {
        uint16_t frames[ESC_MAX_MOTORS];
        LbPin    res[ESC_MAX_MOTORS];
        double   dt = 0;
        int      pass = 0, tries = 0;

        for (int m = 0; m < count; m++) {
            uint16_t f = pat[m % 4];
            frames[m] = bad_checksum(set ? (uint16_t)~f : f);
        }
        /* A preempted read loop spoils one attempt; another settles it. */
        while (tries < LB_TRIES && !pass) {
            tries++;
            if (lb_dshot_once(gpios, count, frames, &info, res, &dt) < 0) return -1;
            pass = 1;
            for (int m = 0; m < count; m++)
                if (!res[m].ok) pass = 0;
        }

        printf("  set %d, %.0f ns per sample, %d %s\n", set + 1, dt, tries,
               tries == 1 ? "try" : "tries");
        for (int m = 0; m < count; m++) {
            const LbPin *r = &res[m];
            if (r->pulses != LB_BITS)
                printf("    GPIO%-2d sent 0x%04X  read %d pulses instead of %d%s  FAIL\n",
                       gpios[m], frames[m], r->pulses, LB_BITS,
                       r->idle_high ? ", line left high" : "");
            else
                printf("    GPIO%-2d sent 0x%04X  read 0x%04X  T0H %.0f  T1H %.0f  "
                       "bit %.0f ns%s  %s\n",
                       gpios[m], frames[m], r->got, r->t0h_ns, r->t1h_ns, r->bit_ns,
                       r->idle_high ? "  line left high" : "", r->ok ? "ok" : "FAIL");
        }
        if (dt * 3.0 > info.t0h_ns)
            printf("    ! %.0f ns per sample is coarse against a %u ns T0H; "
                   "a slower speed gives a firmer check\n", dt, (unsigned)info.t0h_ns);
        if (!pass) all_ok = 0;
    }
    return all_ok ? 0 : 1;
}

/* =========================================================================
 * Analog loopback: every read of the level register is followed by one of
 * the counter, so a pin change first seen on read i lies between counter
 * reads i-2 and i. A width is the fall less the rise, known to the sum of
 * half their spans. A try counts when that is within LB_UNC_READS reads of
 * its own pace: how fast the loop reads depends on the board and on where
 * the code lands, and only a read held up at an edge spoils the width.
 * ========================================================================= */
typedef struct {
    int    rises, falls, high_after;
    double rise_ns, rise_span, fall_ns, fall_span;
} LbEdge;

static int lb_analog_once(const int *gpios, int count, const uint32_t *width_ns,
                          uint32_t frame_ns, LbEdge *e, double *poll_ns)
{
    const double tick = smi_hw_tick_ns();
    uint32_t mask = 0;
    for (int m = 0; m < count; m++) mask |= 1u << gpios[m];
    memset(e, 0, sizeof(*e) * (size_t)count);

    while (analog_busy())
        ;
    uint32_t last = analog_read_pins() & mask;
    uint64_t t0 = smi_hw_ticks();
    if (analog_send(width_ns) != 0) return -1;

    const uint64_t limit = (uint64_t)((frame_ns + 30000.0) / tick);
    uint64_t prev = t0, tb_next = t0;
    unsigned polls = 0;
    for (;;) {
        uint32_t v  = analog_read_pins() & mask;
        uint64_t t  = smi_hw_ticks();
        uint64_t tb = tb_next;
        tb_next = prev;
        prev    = t;
        polls++;
        uint32_t ch = v ^ last;
        if (ch) {
            double mid  = ((double)(tb - t0) + (double)(t - tb) / 2.0) * tick;
            double span = (double)(t - tb) * tick;
            for (int m = 0; m < count; m++) {
                uint32_t b = 1u << gpios[m];
                if (!(ch & b)) continue;
                if (v & b) { e[m].rises++; e[m].rise_ns = mid; e[m].rise_span = span; }
                else       { e[m].falls++; e[m].fall_ns = mid; e[m].fall_span = span; }
            }
        }
        last = v;
        if (t - t0 > limit) break;
    }
    for (int m = 0; m < count; m++)
        e[m].high_after = (last >> gpios[m]) & 1u;
    *poll_ns = (double)(prev - t0) * tick / polls;
    return 0;
}

/* Two sets of widths between half of stop and stop, every pin different and
 * off a FIFO word boundary by 1-4 samples, the second set in reverse order. */
static int lb_analog(const int *gpios, int count, const EscProtoCtx *esc)
{
    AnalogInfo info;
    analog_get_info(&info);
    const double step = info.sample_ps / 1000.0;
    const int    stop = esc_proto_min_value(esc);
    int all_ok = 1;

    printf("loopback: reading GPIO levels back while pulses go out (step %.3f ns, "
           "none longer than stop, %d ns)\n", step, stop);
    for (int set = 0; set < 2; set++) {
        uint32_t w[ESC_MAX_MOTORS];
        double   want[ESC_MAX_MOTORS];
        LbEdge   e[ESC_MAX_MOTORS];
        double   poll = 0;
        int      pass = 0, tries = 0;

        for (int m = 0; m < count; m++) {
            double   frac    = 0.5 + 0.5 * (set ? count - m : m + 1) / (count + 1.0);
            uint32_t samples = (uint32_t)(frac * stop / step) + (uint32_t)(m % 4) + 1;
            if (samples * step > stop) samples = (uint32_t)(stop / step);
            w[m]    = (uint32_t)(samples * step + 0.5);
            want[m] = samples * step;
        }
        while (tries < LB_TRIES && !pass) {
            tries++;
            if (lb_analog_once(gpios, count, w, info.frame_max_ns, e, &poll) < 0) return -1;
            pass = 1;
            for (int m = 0; m < count; m++) {
                double unc = (e[m].rise_span + e[m].fall_span) / 2.0;
                double err = (e[m].fall_ns - e[m].rise_ns) - want[m];
                if (e[m].rises != 1 || e[m].falls != 1 || e[m].high_after ||
                    unc > LB_UNC_READS * poll || (err < 0 ? -err : err) > unc + LB_SLACK_NS)
                    pass = 0;
            }
        }

        printf("  set %d, %.0f ns per read, %d %s\n", set + 1, poll, tries,
               tries == 1 ? "try" : "tries");
        for (int m = 0; m < count; m++) {
            const LbEdge *p = &e[m];
            double unc = (p->rise_span + p->fall_span) / 2.0;
            double got = p->fall_ns - p->rise_ns;
            double err = got - want[m];
            int ok = p->rises == 1 && p->falls == 1 && !p->high_after &&
                     unc <= LB_UNC_READS * poll && (err < 0 ? -err : err) <= unc + LB_SLACK_NS;
            if (p->rises != 1 || p->falls != 1)
                printf("    GPIO%-2d sent %.3f us  read %d rises, %d falls%s  FAIL\n",
                       gpios[m], want[m] / 1000.0, p->rises, p->falls,
                       p->high_after ? ", line left high" : "");
            else
                printf("    GPIO%-2d sent %.3f us  read %.3f us +- %.3f  (%+.0f ns)%s  %s\n",
                       gpios[m], want[m] / 1000.0, got / 1000.0, unc / 1000.0, err,
                       p->high_after ? "  line left high" : "", ok ? "ok" : "FAIL");
        }
        if (!pass) all_ok = 0;
    }
    return all_ok ? 0 : 1;
}

/* =========================================================================
 * Analog timing check, no pins
 * ========================================================================= */
typedef struct {
    int    frames, judged, stretched, errors;
    double worst_ns;
} TimingResult;

static int timing_check(const EscProtoCtx *esc, int count, int frames, int rate_hz,
                        TimingResult *res)
{
    AnalogInfo info;
    analog_get_info(&info);
    const uint32_t lo = (uint32_t)esc_proto_min_value(esc);
    const uint32_t hi = (uint32_t)esc_proto_max_value(esc);
    double *st = malloc(sizeof(double) * (size_t)frames);
    if (!st) return -1;

    memset(res, 0, sizeof(*res));
    printf("timing: %d frames of random widths %u-%u ns at %d Hz, step %u.%03u ns, "
           "SMI overhead %d ns\n", frames, (unsigned)lo, (unsigned)hi, rate_hz,
           (unsigned)(info.sample_ps / 1000), (unsigned)(info.sample_ps % 1000),
           (int)info.overhead_ns);

    uint32_t seed = 12345;
    double   unc_sum = 0.0;
    int      shown = 0;
    int64_t  period = 1000000000LL / rate_hz, t_next = now_ns();
    for (int f = 0; f < frames && !s_stop; f++) {
        t_next += period;
        sleep_until(t_next);

        uint32_t w[ESC_MAX_MOTORS];
        for (int m = 0; m < count; m++) {
            seed = seed * 1103515245u + 12345u;
            w[m] = lo + (uint32_t)((uint64_t)(hi - lo) * ((seed >> 8) & 0xFFFFu) / 0xFFFFu);
        }
        int64_t tw = now_ns();
        while (analog_busy() && now_ns() - tw < 10000000LL)
            ;
        res->frames++;
        int sr = analog_send(w);
        if (sr != 0) {
            if (res->errors++ < 3) {
                printf("  frame %d: analog_send() returned %d\n", f, sr);
                analog_dump();
            }
            continue;
        }

        AnalogFrameTime t;
        int rc = analog_time_frame(&t);
        if (rc < 0) {
            if (res->errors++ < 3) {
                printf("  frame %d of %u samples did not end cleanly\n", f, (unsigned)t.samples);
                analog_dump();
            }
            continue;
        }
        if (rc > 0) continue;
        st[res->judged++] = t.stretch_ns;
        unc_sum += t.unc_ns;
        if (res->judged == 1 || t.stretch_ns > res->worst_ns) res->worst_ns = t.stretch_ns;
        if (t.stretch_ns - t.unc_ns > STRETCH_LIMIT_NS) {
            res->stretched++;
            if (shown++ < 10)
                printf("  frame %d stretched: ACTIVE %.3f us, %+.3f us (+- %.3f) beyond "
                       "%u samples\n", f, t.active_ns / 1000.0, t.stretch_ns / 1000.0,
                       t.unc_ns / 1000.0, (unsigned)t.samples);
        }
    }

    if (res->judged > 0) {
        int n = res->judged;
        qsort(st, (size_t)n, sizeof(double), cmp_double);
        printf("  judged %d of %d frames (+- %.0f ns on average): stretch median %+.0f, "
               "99%% %+.0f, 99.9%% %+.0f, worst %+.0f ns\n", n, res->frames, unc_sum / n,
               st[n / 2], st[(int)(n * 0.99)], st[(int)(n * 0.999)], res->worst_ns);
    } else {
        printf("  no frame could be timed\n");
    }
    printf("  stretched by more than 1 us beyond its +-: %d   errors: %d\n",
           res->stretched, res->errors);
    analog_get_info(&info);
    printf("  library: dma_errors %u  fifo_errors %u  stall_recover %u  busy_skips %u\n",
           (unsigned)info.dma_errors, (unsigned)info.fifo_errors,
           (unsigned)info.stall_recover, (unsigned)info.busy_skips);
    free(st);
    return (res->judged > 0 && res->stretched == 0 && res->errors == 0) ? 0 : 1;
}

/* =========================================================================
 * Drive at a fixed rate
 * ========================================================================= */
typedef struct {
    uint32_t sent, skipped, held, errors;
    double   apply_avg_us, apply_max_us;
} RunResult;

typedef enum { EDT_NONE, EDT_ONCE, EDT_KEEP } EdtMode;

static void print_edt(const EscTelemetry *t, int gpio)
{
    printf("  GPIO%d", gpio);
    if (!t->edt) {
        printf(" none");
        return;
    }
    if (t->temperature_c >= 0) printf(" %d C", t->temperature_c);
    if (t->voltage_cv >= 0)    printf(" %d.%02d V", t->voltage_cv / 100, t->voltage_cv % 100);
    if (t->current_a >= 0)     printf(" %d A", t->current_a);
    if (t->stress >= 0)        printf(" stress %d", t->stress);
    if (t->status >= 0)        printf(" status 0x%02X", t->status);
    printf(" (alert %u warning %u error %u)", (unsigned)t->status_alerts,
           (unsigned)t->status_warnings, (unsigned)t->status_errors);
    if (t->debug1 >= 0)        printf(" debug %d", t->debug1);
    if (t->debug2 >= 0)        printf("/%d", t->debug2);
}

static int run_loop(EscProtoCtx *esc, const int *gpios, int count, int rate_hz,
                    int value, double arm_s, double run_s, EdtMode edt, RunResult *res)
{
    const int bidir = esc_proto_is_bidir(esc);
    int64_t period_ns = 1000000000LL / rate_hz;

    memset(res, 0, sizeof(*res));
    if (esc_proto_is_digital(esc))
        printf("value %d after %.1f s of stop, %d Hz\n", value, arm_s, rate_hz);
    else
        printf("width %.3f us after %.1f s of stop, %d Hz\n",
               (value ? value : esc_proto_min_value(esc)) / 1000.0, arm_s, rate_hz);

    int64_t  t_start = now_ns(), t_next = t_start, t_report = t_start;
    int64_t  ap_min = 0, ap_max = 0, ap_sum = 0, late_max = 0;
    int64_t  ap_all_sum = 0, ap_all_max = 0;
    uint32_t sent = 0, skipped = 0, held = 0, prev_waits = 0;
    uint32_t prev_replies[ESC_MAX_MOTORS] = { 0 };
    int      edt_asked = 0;

    if (edt == EDT_KEEP && esc_proto_keep_edt(esc, true) != 0) {
        fprintf(stderr, "esc_proto_keep_edt failed\n");
        return -1;
    }
    while (!s_stop) {
        t_next += period_ns;
        sleep_until(t_next);

        int64_t now = now_ns();
        int64_t lag = now - t_next;
        if (lag > late_max) late_max = lag;
        if (lag > 10 * period_ns) t_next = now;     /* fell far behind: resync */
        if (run_s > 0 && (now - t_start) >= (int64_t)(run_s * 1e9)) break;

        int armed = (now - t_start) >= (int64_t)(arm_s * 1e9);
        if (armed && edt == EDT_ONCE && !edt_asked) {
            edt_asked = 1;
            int n = esc_proto_edt(esc, true);
            if (n < 0) {
                fprintf(stderr, "esc_proto_edt failed\n");
                return -1;
            }
            printf("EDT on: %d of %d ESCs answered\n", n, count);
            /* It sent its own frames meanwhile: count answers from here. */
            for (int m = 0; m < count; m++) {
                EscTelemetry t;
                esc_proto_telemetry(esc, m, &t);
                prev_replies[m] = t.replies;
            }
            t_next = now_ns();
            continue;
        }
        esc_proto_set_all(esc, armed ? value : 0);

        int64_t a  = now_ns();
        int     rc = esc_proto_apply(esc);
        int64_t d  = now_ns() - a;
        if (rc < 0) {
            fprintf(stderr, "esc_proto_apply failed\n");
            return -1;
        }
        if (rc == 1) {
            skipped++;
            res->skipped++;
        } else if (rc == 2) {
            held++;
            res->held++;
        } else {
            if (sent == 0 || d < ap_min) ap_min = d;
            if (sent == 0 || d > ap_max) ap_max = d;
            if (d > ap_all_max) ap_all_max = d;
            ap_sum += d;
            ap_all_sum += d;
            sent++;
            res->sent++;
        }

        if (now - t_report >= 1000000000LL) {
            EscProtoStats st;
            esc_proto_stats(esc, &st);
            printf("[%4lld s] sent %u skipped %u | apply %.1f/%.1f/%.1f us | "
                   "late max %.0f us | errors %u\n",
                   (long long)((now - t_start) / 1000000000LL), sent, skipped,
                   ap_min / 1000.0, sent ? ap_sum / 1000.0 / sent : 0.0, ap_max / 1000.0,
                   late_max / 1000.0, (unsigned)st.errors);
            if (bidir) {
                if (edt == EDT_KEEP)
                    printf("        EDT kept: held %u, runs %u\n", held, (unsigned)st.edt_runs);
                printf("        waited %u (longest %.1f us)  early turns %u  eRPM",
                       st.waits - prev_waits, st.wait_max_ns / 1000.0, (unsigned)st.early_turns);
                prev_waits = st.waits;
                int any_edt = edt != EDT_NONE;
                for (int m = 0; m < count; m++) {
                    EscTelemetry t;
                    esc_proto_telemetry(esc, m, &t);
                    printf("  GPIO%d %u (%.0f %%)", gpios[m], t.valid ? t.erpm : 0,
                           sent ? 100.0 * (t.replies - prev_replies[m]) / sent : 0.0);
                    prev_replies[m] = t.replies;
                    if (t.edt) any_edt = 1;
                }
                printf("\n");
                if (any_edt) {
                    printf("        EDT");
                    for (int m = 0; m < count; m++) {
                        EscTelemetry t;
                        esc_proto_telemetry(esc, m, &t);
                        print_edt(&t, gpios[m]);
                    }
                    printf("\n");
                }
            }
            fflush(stdout);
            sent = skipped = held = 0;
            ap_sum = 0;
            late_max = 0;
            t_report = now;
        }
    }

    EscProtoStats st;
    esc_proto_stats(esc, &st);
    res->errors       = st.errors;
    res->apply_avg_us = res->sent ? ap_all_sum / 1000.0 / res->sent : 0.0;
    res->apply_max_us = ap_all_max / 1000.0;
    if (edt == EDT_KEEP)
        printf("frames sent %u, skipped %u, held for EDT %u (runs %u), errors %u\n", res->sent,
               res->skipped, res->held, (unsigned)st.edt_runs, res->errors);
    else
        printf("frames sent %u, skipped %u, errors %u\n", res->sent, res->skipped, res->errors);
    return 0;
}

/* =========================================================================
 * main
 * ========================================================================= */
static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: sudo %s [options] <gpio> [<gpio> ...]     (GPIO %d-%d)\n"
        "  -p <protocol|all>  dshot150 dshot300 dshot600 dshot1200 pwm oneshot125\n"
        "                     oneshot42 multishot, or all in turn (default dshot300)\n"
        "  -r <hz>            apply calls per second (default per protocol)\n"
        "  -t <value>         after arming: DShot 0 or 48-2047, analog width in us; 0 = stop\n"
        "  -a <sec>           stop time before -t takes effect (default 3)\n"
        "  -d <sec>           stop after this long (default: until Ctrl-C; -p all: 2 s each)\n"
        "  -y                 dry run: the SMI runs, the pins are not switched\n"
        "  -s <ns>            analog: the step to aim for (default per protocol)\n"
        "  -c <ch>            DMA channel (default 10)\n"
        "  -b                 bidirectional DShot: print eRPM per motor\n"
        "  -e                 with -b: turn EDT on after the stop time, print its values\n"
        "  -E                 with -b: keep EDT on from the apply calls, print its values\n"
        "  -w <us>            bidirectional: wait this long for the cycle before (default 0)\n"
        "  -l                 loopback check (read the pins back), then exit\n"
        "  -k                 analog timing check without pins (implies -y), then exit\n"
        "  -n <frames>        frames for -k (default 2000)\n",
        prog, SMI_GPIO_MIN, SMI_GPIO_MAX);
}

typedef enum { MODE_RUN, MODE_LOOPBACK, MODE_TIMING } Mode;

typedef struct {
    int  done, pass;
    char line[160];
} ProtoResult;

int main(int argc, char **argv)
{
    const char *proto_arg = "dshot300";
    const char *value_arg = NULL;
    int    rate_hz = 0, wait_us = 0, dma_ch = 0, frames = 2000;
    int    dry = 0, bidir = 0;
    EdtMode edt = EDT_NONE;
    double arm_s = 3.0, run_s = 0.0, sample_ns = 0.0;
    Mode   mode = MODE_RUN;

    int opt;
    while ((opt = getopt(argc, argv, "p:r:t:a:d:ys:c:beEw:lkn:h")) != -1) {
        switch (opt) {
            case 'p': proto_arg = optarg; break;
            case 'r': rate_hz   = atoi(optarg); break;
            case 't': value_arg = optarg; break;
            case 'a': arm_s     = atof(optarg); break;
            case 'd': run_s     = atof(optarg); break;
            case 'y': dry       = 1; break;
            case 's': sample_ns = atof(optarg); break;
            case 'c': dma_ch    = atoi(optarg); break;
            case 'b': bidir     = 1; break;
            case 'e':
            case 'E':
                if (edt != EDT_NONE) {
                    fprintf(stderr, "-e turns EDT on once, -E keeps it on: one of them\n");
                    return 1;
                }
                edt = opt == 'e' ? EDT_ONCE : EDT_KEEP;
                break;
            case 'w': wait_us   = atoi(optarg); break;
            case 'l': mode      = MODE_LOOPBACK; break;
            case 'k': mode      = MODE_TIMING; break;
            case 'n': frames    = atoi(optarg); break;
            default:  usage(argv[0]); return 1;
        }
    }

#ifdef NO_DRIVE
    if (mode == MODE_LOOPBACK) {
        fprintf(stderr, "-l drives the pins: left out of this build (NO_DRIVE)\n");
        return 1;
    }
    if (!dry) printf("NO_DRIVE build: dry run\n");
    dry = 1;
#endif

    int gpios[ESC_MAX_MOTORS];
    int count = argc - optind;
    if (count < 1 || count > ESC_MAX_MOTORS) {
        usage(argv[0]);
        return 1;
    }
    for (int i = 0; i < count; i++)
        gpios[i] = atoi(argv[optind + i]);

    int all = strcmp(proto_arg, "all") == 0;
    int single = all ? -1 : esc_proto_from_name(proto_arg);
    if (!all && single < 0) {
        fprintf(stderr, "-p: unknown protocol \"%s\"\n", proto_arg);
        return 1;
    }
    if (all && (bidir || value_arg || rate_hz)) {
        fprintf(stderr, "-p all runs every protocol at its own rate and stop: "
                "no -b, -t or -r\n");
        return 1;
    }
    if (rate_hz < 0 || rate_hz > 100000) {
        fprintf(stderr, "rate %d out of range\n", rate_hz);
        return 1;
    }
    if (!all && single >= ESC_PROTO_PWM && bidir) {
        fprintf(stderr, "-b is DShot only\n");
        return 1;
    }
    if (mode == MODE_LOOPBACK && (bidir || dry)) {
        fprintf(stderr, "-l reads the pins and decodes plain frames: no -b or -y\n");
        return 1;
    }
    if (mode == MODE_TIMING && (bidir || (!all && single < ESC_PROTO_PWM))) {
        fprintf(stderr, "-k times analog frames: an analog protocol, no -b\n");
        return 1;
    }
    if (mode == MODE_TIMING && frames < 1) {
        fprintf(stderr, "-n takes a frame count\n");
        return 1;
    }
    if (wait_us < 0 || (wait_us > 0 && !bidir)) {
        fprintf(stderr, "-w takes a wait in microseconds and goes with -b\n");
        return 1;
    }
    if (edt != EDT_NONE && (!bidir || mode != MODE_RUN)) {
        fprintf(stderr, "-e and -E read EDT from the replies: they go with -b, not -l or -k\n");
        return 1;
    }

    int value = 0;
    if (value_arg) {
        if (single < ESC_PROTO_PWM) {
            value = atoi(value_arg);
            if (value != 0 && (value < 48 || value > 2047)) {
                fprintf(stderr, "-t takes 0 (MOTOR_STOP) or 48-2047, got %d\n", value);
                return 1;
            }
        } else {
            double us = atof(value_arg);
            value = (int)(us * 1000.0 + 0.5);
        }
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
        perror("mlockall");
    struct sched_param sp = { .sched_priority = RT_PRIORITY };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
        perror("sched_setscheduler(SCHED_FIFO)");

    ProtoResult results[ESC_PROTO_COUNT];
    memset(results, 0, sizeof(results));
    int first = all ? 0 : single, last = all ? ESC_PROTO_COUNT - 1 : single;
    int failed = 0;

    for (int p = first; p <= last && !s_stop; p++) {
        ProtoResult *r = &results[p];
        int digital = p < ESC_PROTO_PWM;
        if (mode == MODE_TIMING && digital) {
            snprintf(r->line, sizeof(r->line), "-     (-k times analog frames only)");
            r->done = 1;
            r->pass = 1;
            continue;
        }
        printf("\n==== %s ====\n", esc_proto_name((EscProto)p));

        esc_proto_set_dry_run(dry || mode == MODE_TIMING);
        esc_proto_set_bidir(bidir);
        esc_proto_set_wait_us(wait_us);
        esc_proto_set_dma_channel(dma_ch);
        esc_proto_set_sample_ns(sample_ns);
        EscProtoCtx *esc = esc_proto_init((EscProto)p, gpios, count);
        r->done = 1;
        if (!esc) {
            snprintf(r->line, sizeof(r->line), "FAIL  init");
            failed = 1;
            if (!all) return 1;
            continue;
        }
        if (value && !digital &&
            (value < esc_proto_min_value(esc) || value > esc_proto_max_value(esc))) {
            fprintf(stderr, "-t takes 0 (stop) or %.3f-%.3f us for %s\n",
                    esc_proto_min_value(esc) / 1000.0, esc_proto_max_value(esc) / 1000.0,
                    esc_proto_name((EscProto)p));
            esc_proto_deinit(esc);
            return 1;
        }

        int rc = 0;
        if (mode == MODE_LOOPBACK) {
            rc = digital ? lb_dshot(gpios, count) : lb_analog(gpios, count, esc);
            const char *verdict = rc == 0 ? "PASS" : rc == 3 ? "-   " : "FAIL";
            printf("loopback: %s\n", rc == 3 ? "no verdict" : verdict);
            snprintf(r->line, sizeof(r->line), "%s  loopback%s", verdict,
                     rc == 3 ? " (reads too slow for this speed)" : "");
            if (rc == 3) rc = 0;
        } else if (mode == MODE_TIMING) {
            TimingResult t;
            int hz = rate_hz ? rate_hz : s_default_hz[p];
            rc = timing_check(esc, count, frames, hz, &t);
            printf("timing: %s\n", rc == 0 ? "PASS" : "FAIL");
            snprintf(r->line, sizeof(r->line), "%s  judged %d/%d  stretched %d  errors %d  "
                     "worst %+.0f ns", rc == 0 ? "PASS" : "FAIL", t.judged, t.frames,
                     t.stretched, t.errors, t.worst_ns);
        } else {
            int hz = rate_hz ? rate_hz : s_default_hz[p];
            int64_t period_ns = 1000000000LL / hz;
            uint32_t frame_ns = esc_proto_frame_ns(esc);
            int64_t idle = digital ? DSHOT_MIN_IDLE_NS : ANALOG_MIN_IDLE_NS;
            if (esc_proto_is_bidir(esc) ? period_ns + wait_us * 1000LL < (int64_t)frame_ns
                                        : period_ns < (int64_t)frame_ns + idle) {
                fprintf(stderr, "%d Hz is quicker than a %u ns %s%s\n", hz,
                        (unsigned)frame_ns, esc_proto_is_bidir(esc) ? "bidirectional cycle" : "frame",
                        esc_proto_is_bidir(esc) ? "; -w can wait out the difference" : " and its gap");
                esc_proto_deinit(esc);
                return 1;
            }
            if (!dry && value != 0)
                printf("! The motor will spin. Propellers off.\n");
            RunResult rr;
            rc = run_loop(esc, gpios, count, hz, value, all ? 0.0 : arm_s,
                          (all && run_s <= 0) ? ALL_RUN_S : run_s, edt, &rr);
            if (rc == 0 && (rr.errors || rr.sent == 0)) rc = 1;
            snprintf(r->line, sizeof(r->line), "%s  %d Hz  sent %u  skipped %u  errors %u  "
                     "apply %.1f/%.1f us", rc == 0 ? "PASS" : "FAIL", hz, rr.sent,
                     rr.skipped, rr.errors, rr.apply_avg_us, rr.apply_max_us);
        }
        r->pass = (rc == 0);
        if (!r->pass) failed = 1;
        esc_proto_dump(esc);
        esc_proto_deinit(esc);
    }

    if (all) {
        printf("\n==== summary%s ====\n", dry || mode == MODE_TIMING ? " (dry run)" : "");
        for (int p = 0; p < ESC_PROTO_COUNT; p++) {
            if (!results[p].done) continue;
            printf("  %-11s %s\n", esc_proto_name((EscProto)p), results[p].line);
        }
    }
    return failed ? 2 : 0;
}
