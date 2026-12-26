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
 * esc.h — ESC protocol library: DShot and the analog protocols on the SMI
 *
 * One per-motor interface for every protocol. A program includes this header
 * and compiles esc.c, dshot.c, dshot_telem.c, analog.c and smi_hw.c.
 *
 *   - DShot150/300/600/1200, plain or bidirectional (esc_proto_set_bidir).
 *   - PWM, OneShot125, OneShot42 and MultiShot.
 *   Plain DShot needs nothing but root. Bidirectional DShot and the analog
 *   protocols also need the dma-buffer kernel module of pi-dma-buffer and a
 *   DMA channel nothing else drives (smi_hw.h).
 *   - Pins are GPIO 8-25 (SMI data lines). Analog steps are finest on
 *     GPIO 8-15.
 *   - Nothing repeats on its own. Every apply/arm/stop/command puts exactly
 *     one frame on the wire, so the caller has to keep calling
 *     esc_proto_apply() at its control rate, also while idle. An ESC that
 *     stops seeing frames stops the motor. Analog frames start at least a
 *     frame period apart (esc_proto_set_frame_period_ns), so a caller
 *     quicker than that has frames skipped rather than an ESC rate beyond
 *     the protocol's. esc_proto_edt() and esc_proto_deinit() are the
 *     exceptions: they send a run of frames themselves, and sleep. With
 *     esc_proto_keep_edt() on, a stop frame now and then gives way to a
 *     DShot command, or to none at all.
 */

#ifndef ESC_H
#define ESC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Values: DShot throttle for DShot, a pulse width in nanoseconds for the
 * analog protocols, and 0 for stop in both (MOTOR_STOP, or the shortest
 * pulse). esc_proto_min_value/max_value give the range:
 *     DShot        48 - 2047
 *     PWM          1000000 - 2000000 ns
 *     OneShot125    125000 -  250000 ns
 *     OneShot42      41667 -   83333 ns
 *     MultiShot       5000 -   25000 ns */
typedef enum {
    ESC_PROTO_DSHOT150   = 0,
    ESC_PROTO_DSHOT300   = 1,
    ESC_PROTO_DSHOT600   = 2,
    ESC_PROTO_DSHOT1200  = 3,
    ESC_PROTO_PWM        = 4,
    ESC_PROTO_ONESHOT125 = 5,
    ESC_PROTO_ONESHOT42  = 6,
    ESC_PROTO_MULTISHOT  = 7,
    ESC_PROTO_COUNT
} EscProto;

#define ESC_MAX_MOTORS  8

/* How long esc_proto_deinit() keeps sending stop before it lets go of the
 * pins. */
#define SAFE_END_MILLIS 50

typedef struct EscProtoCtx EscProtoCtx;

/*
 *   gpios[] : array of GPIO numbers (8-25)
 *   count   : 1-ESC_MAX_MOTORS
 * Maps the registers, sets up and self-tests the SMI (and the DMA channel),
 * then sends one stop frame and waits for it to go out. Every motor starts
 * at 0 (stop). Needs root. Returns
 * NULL on failure. Only one context may exist at a time, and one program may
 * drive the SMI: init holds /run/pi-smi.lock (flock) until deinit or the
 * program's end, and fails while another program holds it.
 */
EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count);

/* Sends stop for SAFE_END_MILLIS, then leaves the pins as plain outputs
 * driven low. Sleeps, so not for a real-time thread. NULL-safe. */
void esc_proto_deinit(EscProtoCtx *ctx);

/*
 * value within [min_value, max_value], or 0 (stop). Changes are buffered
 * until esc_proto_apply(). Any other value goes in as the nearer end of the
 * range, so a motor never keeps an older value; EscProtoStats.clamped counts
 * those. DShot 1-47 are commands: esc_proto_command(). No syscalls. Returns
 * 0, 1 (clamped), or -1 (a gpio not given to esc_proto_init()).
 */
int esc_proto_set(EscProtoCtx *ctx, int gpio, int value);
int esc_proto_set_all(EscProtoCtx *ctx, int value);

/*
 * Put one frame with the buffered values on the wire. No syscalls, so it can
 * be called from a real-time thread. Returns
 *    0  frame started
 *    1  the previous frame was still going out (analog: or started less than
 *       the frame period ago), so this one was skipped
 *    2  held back: esc_proto_keep_edt() is sending a run of DShot commands
 *       to the stopped motors, and no frame may come between them
 *   -1  error
 * Called slower than one frame time (esc_proto_frame_ns) it never returns 1;
 * bidirectional, one cycle, less the wait set with esc_proto_set_wait_us().
 */
int esc_proto_apply(EscProtoCtx *ctx);

/* Set every motor to 0 (stop) and send one stop frame, as set_all(ctx, 0)
 * and apply would. An ESC arms on a stream of them, so keep calling this
 * until it has. */
int esc_proto_arm(EscProtoCtx *ctx);

/* Send one stop frame. The buffered values are kept. */
int esc_proto_stop(EscProtoCtx *ctx);

/*
 * DShot only. One frame of DShot command cmd (1-47) to motor motor_idx (init
 * gpios[] order), or to every motor with -1; the others get stop. The frame
 * carries the telemetry bit, which ESCs need to take a command. The buffered
 * values are kept. No syscalls. Returns as esc_proto_apply(), and -1 for a
 * bad argument or while the last frame out had throttle in it: send stop
 * first.
 * An ESC acts on a command only with its motor stopped and, for most, after
 * the same command several times in a row (the EDT spec asks for at least 6;
 * Betaflight sends 10, 1 ms apart). What each command does is the
 * firmware's. 9 and 10 turn 3D mode (the motor spinning both ways) off and
 * on, which Bluejay and AM32 call bidirectional; bidirectional DShot takes no
 * command.
 */
int esc_proto_command(EscProtoCtx *ctx, int motor_idx, int cmd);

/*
 * DShot only. Turn Extended DShot Telemetry on (or off) in every ESC: DShot
 * command 13 (14) ten times 1 ms apart, then, bidirectional, stop frames
 * until every ESC has answered, for up to ESC_EDT_ANSWER_MS. Call it with
 * the motors stopped and the ESCs armed on stop frames (Betaflight streams
 * them for 3 s first); ESCs forget EDT at power-off. Sleeps, so not for a
 * real-time thread (esc_proto_keep_edt() is); call it in place of the apply
 * calls. Returns how many
 * ESCs answered (0 when not bidirectional: there are no answers to read),
 * or -1 as esc_proto_command(). An ESC without EDT does not answer and keeps
 * sending eRPM alone.
 */
#define ESC_EDT_ANSWER_MS  100
int esc_proto_edt(EscProtoCtx *ctx, bool on);

/*
 * Bidirectional DShot only. Keep EDT on in every ESC that has it, from the
 * apply/arm/stop calls themselves: EDT for a real-time loop, which cannot
 * sleep through esc_proto_edt(). An ESC gets a run of EDT on when all of
 *   - the frames asked for have been stop only, for ESC_EDT_QUIET_MS,
 *   - it has answered without a break of ESC_EDT_SILENT_MS for
 *     ESC_EDT_SETTLE_MS, the last eRPM 0 (motor stopped),
 *   - it has sent no EDT frame for ESC_EDT_LOST_MS.
 * The run is esc_proto_edt()'s: command 13 ten times, at least 1 ms apart,
 * in place of stop frames. The calls in between, and for 1 ms after, return
 * 2 and send nothing: about 10 ms in all. A frame with throttle in it ends
 * the run and goes out at once, as it would have; esc_proto_command() ends
 * it too, and the quiet time starts over after either. An ESC that leaves a
 * run unanswered gets the next ESC_EDT_RETRY_MS later, then twice that, up
 * to ESC_EDT_TRIES runs, then none until it has been silent for
 * ESC_EDT_SILENT_MS (powered off, say) and answers again: EDT comes back
 * after an ESC power cycle by itself, at the first stop. Off by default.
 * esc_proto_edt(ctx, false) lasts only until the next run: turn this off
 * first. No syscalls. Returns 0, or -1 (not bidirectional DShot).
 */
#define ESC_EDT_QUIET_MS   1000
#define ESC_EDT_SILENT_MS   500
#define ESC_EDT_SETTLE_MS  1000
#define ESC_EDT_LOST_MS    2000
#define ESC_EDT_RETRY_MS   1000
#define ESC_EDT_TRIES         5
int esc_proto_keep_edt(EscProtoCtx *ctx, bool on);

int esc_proto_min_value(const EscProtoCtx *ctx);
int esc_proto_max_value(const EscProtoCtx *ctx);
int esc_proto_motor_count(const EscProtoCtx *ctx);
int esc_proto_current_value(const EscProtoCtx *ctx, int motor_idx);
const char *esc_proto_name(EscProto proto);
/* "dshot600", "pwm", "oneshot125" ... (any case) -> EscProto, or -1. */
int esc_proto_from_name(const char *name);
int esc_proto_is_digital(const EscProtoCtx *ctx);

/* The longest frame (analog: the frame period, if longer), or one
 * bidirectional cycle. Sends closer together than this skip frames. */
uint32_t esc_proto_frame_ns(const EscProtoCtx *ctx);

/* Analog: the step of a pulse width, one SMI sample, in picoseconds. 0 for
 * DShot. */
uint32_t esc_proto_step_ps(const EscProtoCtx *ctx);

/* Print the SMI (and DMA) registers and counters. NULL-safe. */
void esc_proto_dump(const EscProtoCtx *ctx);

/* Call before esc_proto_init(). With dry run on, the SMI is set up and run
 * the same but the pins are left alone. Off by default; always on when built
 * with NO_DRIVE. */
void esc_proto_set_dry_run(bool on);

/* Call before esc_proto_init(). The DMA channel of bidirectional DShot and
 * the analog protocols: 1-14 (1-10 on a BCM2711), 0 = ESC_DMA_CHANNEL (10). */
void esc_proto_set_dma_channel(int channel);

/* Call before esc_proto_init(). Analog: the step to aim for, in ns; init
 * takes the nearest the SMI clock makes, no shorter than 80 ns per FIFO word
 * (20 ns on GPIO 8-15, 40 up to GPIO 23, 80 above). 0 (the default) = the
 * protocol's: PWM 250, OneShot125 64, OneShot42 and MultiShot 20. */
void esc_proto_set_sample_ns(double ns);

/* Call before esc_proto_init(). Analog: the shortest time from one frame's
 * start to the next, in ns. A send sooner is skipped (apply returns 1),
 * whatever the widths; the line rests low until the period is over. 0 (the
 * default) = the protocol's longest pulse: PWM 2 ms, OneShot125 250 us,
 * OneShot42 83.3 us, MultiShot 25 us, so the rate never goes past what the
 * protocol allows. Longer for an ESC that wants a slower rate: 20000000 for
 * 50 Hz PWM, or Betaflight's limits, which also leave a low time at the
 * longest pulse: PWM 2083333 (480 Hz), OneShot125 500000, OneShot42 100000,
 * MultiShot 31250. The period counts from the frame's start, a few us after
 * the apply that sent it, so the pass after a late one can find it still
 * running: a loop that sends on every pass keeps the period under its
 * interval by its worst lateness plus about 5 us. esc_proto_init() fails
 * with one set for DShot. */
void esc_proto_set_frame_period_ns(uint32_t ns);

/* Call before esc_proto_init(). Analog: lets the longest pulse go past the
 * protocol's by this part of its range, 0 to ESC_OVER_RANGE_MAX. 0.02 makes
 * PWM 1000000-2020000 ns and MultiShot 5000-25400 ns: ESCs that can be
 * calibrated to a full throttle past 2000 us need it. esc_proto_max_value()
 * and the default frame period follow. No effect on DShot. 0 = the default. */
#define ESC_OVER_RANGE_MAX  0.05
void esc_proto_set_over_range(double frac);

/* Frames skipped because the previous one was still going out (analog: or
 * started less than the frame period ago). */
unsigned esc_proto_skipped(const EscProtoCtx *ctx);

/* Call before esc_proto_init(). Bidirectional DShot: every frame goes out
 * inverted and the ESCs answer it with their eRPM, which each apply/arm/stop
 * reads back from the frame before. Needs the dma-buffer module and a DMA
 * channel; esc_proto_init() fails without them, and for analog protocols.
 * Off by default. */
void esc_proto_set_bidir(bool on);
int  esc_proto_is_bidir(const EscProtoCtx *ctx);

/* Call before esc_proto_init(). Bidirectional: how long apply/arm/stop may
 * wait for the cycle before to end, rather than skip their frame. For sends
 * spaced close to one cycle with some jitter. 0 (the default) = never wait. */
void esc_proto_set_wait_us(int us);

/* Bidirectional: one cycle as timed at init, from the send until the pins
 * drive again after the reply window. 0 when not bidirectional. */
uint32_t esc_proto_cycle_ns(const EscProtoCtx *ctx);

/* Bidirectional: decode the replies to the last frame now, rather than in
 * the next apply/arm/stop, so that esc_proto_telemetry() has them early and
 * the next send does less. Nothing to do (no reply waiting, cycle still
 * running, not bidirectional) is fine: the send takes them as before.
 * Same thread as set/apply/arm/stop. */
void esc_proto_take_replies(EscProtoCtx *ctx);

typedef struct {
    uint32_t sent;           /* frames put on the wire */
    uint32_t skipped;        /* frames skipped, the one before still running
                                (analog: or in its frame period) */
    uint32_t errors;         /* FIFO or DMA errors, stalls recovered */
    uint32_t clamped;        /* set/set_all values outside the range, clamped */
    uint32_t waits;          /* bidirectional: sends that waited for the cycle before */
    uint32_t wait_max_ns;    /* the longest of those waits */
    uint32_t early_turns;    /* bidirectional: cycles that turned the pins around
                                with the SMI still sending (DshotInfo.early_turns) */
    uint32_t edt_runs;       /* esc_proto_keep_edt: runs of EDT on sent in full */
    uint32_t edt_held;       /* esc_proto_keep_edt: sends held back for them (returned 2) */
} EscProtoStats;

/* Counters since init. Same thread as set/apply/arm/stop. */
void esc_proto_stats(const EscProtoCtx *ctx, EscProtoStats *out);

/* EscTelemetry.status bits, each set once in the status frame after the
 * event. In Bluejay, ALERT is a demag. WARNING is what it calls a desync:
 * the demag metric (stress) passed its power-off threshold, so it cut the
 * drive until the next commutation to keep in step. The motor did not lose
 * sync and runs on. ERROR is a stall: the motor dropped out of run mode with
 * throttle still on. ALERT and WARNING are common under load. */
#define ESC_EDT_STATUS_ALERT       0x80
#define ESC_EDT_STATUS_WARNING     0x40
#define ESC_EDT_STATUS_ERROR       0x20
#define ESC_EDT_STATUS_MAX_STRESS  0x0F    /* the highest stress, 0-15 (Bluejay:
                                              since the motor started,
                                              (metric - 120) / 9) */

/* Extended DShot Telemetry (EDT: esc_proto_edt, esc_proto_keep_edt) values
 * are the last the ESC sent, -1 until it has sent one. Which of them come,
 * and how often, is the firmware's choice: in their current sources Bluejay
 * sends stress, status, temperature and its debug values, AM32 current,
 * voltage and temperature. An ESC forgets EDT at power-off without a word:
 * edt_age_frames tells how fresh the values are. */
typedef struct {
    bool     valid;          /* an eRPM reply has arrived */
    uint32_t erpm;           /* electrical rpm of the last eRPM reply, 0 = stopped */
    uint32_t age_frames;     /* frames read back since that reply */
    bool     edt;            /* EDT frames have arrived, and no answer to EDT off since */
    uint32_t edt_age_frames; /* frames read back since the last EDT frame (since init
                                before the first) */
    int      temperature_c;  /* EDT, deg C */
    int      voltage_cv;     /* EDT, 0.01 V (0.25 V steps) */
    int      current_a;      /* EDT, A */
    int      stress;         /* EDT, 0-255 (Bluejay: its demag metric, 120 when
                                running without demag) */
    int      status;         /* EDT, ESC_EDT_STATUS_* */
    int      debug1, debug2; /* EDT, the firmware's own meaning */
    uint32_t status_alerts;  /* EDT status frames with the alert bit, since init */
    uint32_t status_warnings;
    uint32_t status_errors;
    uint32_t replies;        /* frames answered and decoded */
    uint32_t missing;        /* frames the ESC did not answer */
    uint32_t bad;            /* answers that failed GCR or CRC */
} EscTelemetry;

/* The telemetry of motor motor_idx (init gpios[] order) as of the last
 * apply/arm/stop. Not thread-safe against them: call from the same thread.
 * Returns 0, or -1 (not bidirectional / bad index). */
int esc_proto_telemetry(const EscProtoCtx *ctx, int motor_idx, EscTelemetry *out);

#ifdef __cplusplus
}
#endif

#endif /* ESC_H */
