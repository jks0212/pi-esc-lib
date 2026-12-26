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

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include "esc.h"
#include "dshot.h"
#include "dshot_telem.h"
#include "analog.h"
#include "smi_hw.h"

#define DSHOT_MIN   48
#define DSHOT_MAX   2047
#define DSHOT_CMD_MAX       47
#define CMD_REPEATS         10      /* what Betaflight sends */
#define CMD_GAP_US          1000
#define CMD_GAP_NS          (CMD_GAP_US * 1000LL)
#define MS_NS(ms)           ((int64_t)(ms) * 1000000LL)

/* esc_proto_keep_edt */
typedef struct {
    bool     on;
    int      sent;                          /* command frames of the run going out, -1 none */
    uint32_t mask;                          /* its motors */
    int64_t  last_ns;                       /* its last command frame */
    int64_t  quiet_ns;                      /* the last frame asked with throttle, or a command */
    uint32_t replies[ESC_MAX_MOTORS];       /* the counts as last looked at */
    uint32_t edt_frames[ESC_MAX_MOTORS];
    bool     heard[ESC_MAX_MOTORS];         /* an answer since keeping began */
    int64_t  heard_ns[ESC_MAX_MOTORS];      /* the last answer */
    int64_t  since_ns[ESC_MAX_MOTORS];      /* answering without a break since */
    bool     edt[ESC_MAX_MOTORS];           /* an EDT frame since keeping began */
    int64_t  edt_ns[ESC_MAX_MOTORS];        /* the last EDT frame */
    int      tries[ESC_MAX_MOTORS];         /* runs since the last EDT frame or silence */
    int64_t  next_ns[ESC_MAX_MOTORS];       /* no run before */
} EdtKeep;

typedef struct {
    const char *name;
    const char *key;        /* esc_proto_from_name() */
    bool        digital;
    int         kbit;       /* DShot */
    int         min, max;   /* values */
    double      sample_ns;  /* analog: default step */
} EscProtoInfo;

static const EscProtoInfo PROTO_TABLE[ESC_PROTO_COUNT] = {
    [ESC_PROTO_DSHOT150]   = { "DShot150",   "dshot150",   true,   150, DSHOT_MIN, DSHOT_MAX, 0 },
    [ESC_PROTO_DSHOT300]   = { "DShot300",   "dshot300",   true,   300, DSHOT_MIN, DSHOT_MAX, 0 },
    [ESC_PROTO_DSHOT600]   = { "DShot600",   "dshot600",   true,   600, DSHOT_MIN, DSHOT_MAX, 0 },
    [ESC_PROTO_DSHOT1200]  = { "DShot1200",  "dshot1200",  true,  1200, DSHOT_MIN, DSHOT_MAX, 0 },
    [ESC_PROTO_PWM]        = { "PWM",        "pwm",        false,    0, 1000000, 2000000, 250.0 },
    [ESC_PROTO_ONESHOT125] = { "OneShot125", "oneshot125", false,    0,  125000,  250000,  64.0 },
    [ESC_PROTO_ONESHOT42]  = { "OneShot42",  "oneshot42",  false,    0,   41667,   83333,  20.0 },
    [ESC_PROTO_MULTISHOT]  = { "MultiShot",  "multishot",  false,    0,    5000,   25000,  20.0 },
};

struct EscProtoCtx {
    const EscProtoInfo *proto;
    int                 max;            /* proto->max, or past it (esc_proto_set_over_range) */
    int                 gpios[ESC_MAX_MOTORS];
    int                 current[ESC_MAX_MOTORS];
    int                 count;
    unsigned            skipped;
    unsigned            clamped;        /* set values outside [min, max] */
    bool                throttle_out;   /* the last frame out had throttle in it */
    /* bidirectional */
    bool                bidir;
    DshotTelemTiming    timing;
    EscTelemetry        telem[ESC_MAX_MOTORS];
    uint32_t            edt_on_frames[ESC_MAX_MOTORS];    /* EDT frames other than the off answer */
    uint32_t            edt_off_frames[ESC_MAX_MOTORS];   /* answers to EDT off */
    DshotReplyEdges     edges;
    EdtKeep             keep;
    uint32_t            edt_runs, edt_held;
};

static const int s_stop[ESC_MAX_MOTORS];

static bool         s_dry_run     = false;
static bool         s_bidir       = false;
static int          s_wait_ns     = 0;
static int          s_dma_channel = 0;
static double       s_sample_ns   = 0.0;
static uint32_t     s_period_ns   = 0;
static double       s_over_range  = 0.0;
static EscProtoCtx *s_active      = NULL;

/* Decode the replies to the frame before this one. */
static void s_take_replies(EscProtoCtx *ctx)
{
    DshotReplyEdges *e = &ctx->edges;
    if (dshot_bidir_collect_edges(e) <= 0) return;
    for (int m = 0; m < ctx->count; m++) {
        EscTelemetry *t = &ctx->telem[m];
        DshotTelem    r;
        int rc = e->overflow[m] ? DSHOT_TELEM_BAD_LENGTH
               : dshot_telem_decode_timed(&ctx->timing, e->first_level[m],
                                          e->edge[m], e->n_edges[m], &r);
        t->age_frames++;
        t->edt_age_frames++;
        if (rc == DSHOT_TELEM_NO_REPLY) { t->missing++; continue; }
        if (rc != DSHOT_TELEM_OK)       { t->bad++;     continue; }
        t->replies++;
        if (r.kind == DSHOT_TELEM_ERPM) {
            t->valid      = true;
            t->erpm       = r.erpm;
            t->age_frames = 0;
            continue;
        }
        if (r.data12 == DSHOT_EDT_OFF_DATA) {
            t->edt = false;
            ctx->edt_off_frames[m]++;
            continue;
        }
        t->edt = true;
        t->edt_age_frames = 0;
        ctx->edt_on_frames[m]++;
        switch (r.edt_type) {
        case DSHOT_EDT_TEMPERATURE: t->temperature_c = r.edt_value;      break;
        case DSHOT_EDT_VOLTAGE:     t->voltage_cv    = r.edt_value * 25; break;
        case DSHOT_EDT_CURRENT:     t->current_a     = r.edt_value;      break;
        case DSHOT_EDT_DEBUG1:      t->debug1        = r.edt_value;      break;
        case DSHOT_EDT_DEBUG2:      t->debug2        = r.edt_value;      break;
        case DSHOT_EDT_STRESS:      t->stress        = r.edt_value;      break;
        case DSHOT_EDT_STATUS:
            t->status = r.edt_value;
            if (r.edt_value & ESC_EDT_STATUS_ALERT)   t->status_alerts++;
            if (r.edt_value & ESC_EDT_STATUS_WARNING) t->status_warnings++;
            if (r.edt_value & ESC_EDT_STATUS_ERROR)   t->status_errors++;
            break;
        }
    }
}

/* What a send returned, as apply returns it. */
static int s_sent(EscProtoCtx *ctx, int rc, bool throttle)
{
    if (rc == -2) {
        ctx->skipped++;
        return 1;
    }
    if (rc == 0) ctx->throttle_out = throttle;
    return rc;
}

/* One DShot frame, after the replies to the one before. When those were
 * not in yet but came in before the send, the send kept them: they are
 * decoded after it, while the frame goes out. */
static int s_send_dshot(EscProtoCtx *ctx, const uint16_t *v, uint32_t telem_mask)
{
    if (!ctx->bidir) return dshot_send_telem(v, telem_mask);
    s_take_replies(ctx);
    int rc = dshot_send_telem(v, telem_mask);
    if (dshot_bidir_kept()) s_take_replies(ctx);
    return rc;
}

/* One frame of values (0 = stop). 0 sent, 1 skipped (previous frame still on
 * the wire), -1 error. */
static int s_send(EscProtoCtx *ctx, const int *values)
{
    int  rc;
    bool throttle = false;
    for (int m = 0; m < ctx->count; m++)
        if (values[m]) throttle = true;
    if (ctx->proto->digital) {
        uint16_t v[ESC_MAX_MOTORS];
        for (int m = 0; m < ctx->count; m++) v[m] = (uint16_t)values[m];
        rc = s_send_dshot(ctx, v, 0);
    } else {
        uint32_t w[ESC_MAX_MOTORS];
        for (int m = 0; m < ctx->count; m++)
            w[m] = (uint32_t)(values[m] ? values[m] : ctx->proto->min);
        rc = analog_send(w);
    }
    return s_sent(ctx, rc, throttle);
}

static int s_send_stop(EscProtoCtx *ctx)
{
    return s_send(ctx, s_stop);
}

/* One frame of DShot command cmd to the motors in mask, stop to the others,
 * with their telemetry bits set. */
static int s_send_command(EscProtoCtx *ctx, uint32_t mask, int cmd)
{
    uint16_t v[ESC_MAX_MOTORS] = { 0 };
    for (int m = 0; m < ctx->count; m++)
        if (mask & (1u << m)) v[m] = (uint16_t)cmd;
    return s_sent(ctx, s_send_dshot(ctx, v, mask), false);
}

/* esc_proto_keep_edt: take in what the ESCs answered since the last look. */
static void s_edt_listen(EscProtoCtx *ctx, int64_t now)
{
    EdtKeep *k = &ctx->keep;
    for (int m = 0; m < ctx->count; m++) {
        if (ctx->telem[m].replies != k->replies[m]) {
            k->replies[m] = ctx->telem[m].replies;
            if (!k->heard[m] || now - k->heard_ns[m] > MS_NS(ESC_EDT_SILENT_MS)) {
                /* Answering again after a silence: maybe just powered up,
                 * and then EDT is off whatever it was. */
                k->since_ns[m] = now;
                k->tries[m]    = 0;
                k->next_ns[m]  = now;
            }
            k->heard[m]    = true;
            k->heard_ns[m] = now;
        }
        if (ctx->edt_on_frames[m] != k->edt_frames[m]) {
            k->edt_frames[m] = ctx->edt_on_frames[m];
            k->edt[m]        = true;
            k->edt_ns[m]     = now;
            k->tries[m]      = 0;
            k->next_ns[m]    = now;
        }
    }
}

/* esc_proto_keep_edt: whether motor m's ESC is due a run of EDT on. */
static bool s_edt_due(const EscProtoCtx *ctx, int m, int64_t now)
{
    const EdtKeep      *k = &ctx->keep;
    const EscTelemetry *t = &ctx->telem[m];
    if (!k->heard[m] || now - k->heard_ns[m] > MS_NS(ESC_EDT_SILENT_MS)) return false;
    if (now - k->since_ns[m] < MS_NS(ESC_EDT_SETTLE_MS)) return false;
    if (!t->valid || t->erpm != 0) return false;
    if (k->edt[m] && now - k->edt_ns[m] < MS_NS(ESC_EDT_LOST_MS)) return false;
    return k->tries[m] < ESC_EDT_TRIES && now >= k->next_ns[m];
}

/* esc_proto_keep_edt, before a frame of values goes out: true when a run of
 * EDT on takes the send instead, with *rc as apply returns it (2 held back). */
static bool s_edt_turn(EscProtoCtx *ctx, const int *values, int *rc)
{
    EdtKeep *k = &ctx->keep;
    const int64_t now = smi_hw_now_ns();

    s_edt_listen(ctx, now);
    for (int m = 0; m < ctx->count; m++) {
        if (values[m]) {
            k->sent     = -1;
            k->quiet_ns = now;
            return false;
        }
    }

    if (k->sent < 0) {
        if (ctx->throttle_out || now - k->quiet_ns < MS_NS(ESC_EDT_QUIET_MS)) return false;
        uint32_t mask = 0;
        for (int m = 0; m < ctx->count; m++)
            if (s_edt_due(ctx, m, now)) mask |= 1u << m;
        if (!mask) return false;
        k->mask    = mask;
        k->sent    = 0;
        k->last_ns = now - CMD_GAP_NS;
    }

    /* The same command back to back, nothing in between: any other frame
     * would start the ESC's count again. A gap after the last as well, as
     * Betaflight leaves one: the ESC acts on the command in its own time. */
    if (now - k->last_ns < CMD_GAP_NS) {
        ctx->edt_held++;
        *rc = 2;
        return true;
    }
    if (k->sent == CMD_REPEATS) {
        for (int m = 0; m < ctx->count; m++) {
            if (!(k->mask & (1u << m))) continue;
            int n = ++k->tries[m];
            k->next_ns[m] = now + (MS_NS(ESC_EDT_RETRY_MS) << (n - 1));
        }
        k->sent = -1;
        return false;
    }
    *rc = s_send_command(ctx, k->mask, DSHOT_CMD_EDT_ON);
    if (*rc == 0) {
        k->last_ns = now;
        if (++k->sent == CMD_REPEATS) ctx->edt_runs++;
    } else if (*rc < 0) {
        k->sent     = -1;
        k->quiet_ns = now;
    }
    return true;
}

/* apply/arm/stop: one frame of values, unless a run of EDT on takes the turn. */
static int s_send_kept(EscProtoCtx *ctx, const int *values)
{
    int rc;
    if (ctx->keep.on && s_edt_turn(ctx, values, &rc)) return rc;
    return s_send(ctx, values);
}

/* Wait, up to a few frame times, for the last frame to have gone out. The
 * status is read after the clock, so that a preemption cannot end the wait
 * on a stale one. */
static void s_wait_sent(const EscProtoCtx *ctx)
{
    const int64_t limit = 4LL * esc_proto_frame_ns(ctx) + 1000000LL;
    const int64_t t0 = smi_hw_now_ns();
    for (;;) {
        int64_t t = smi_hw_now_ns();
        if (!(ctx->proto->digital ? dshot_busy() : analog_busy())) break;
        if (t - t0 > limit) break;
    }
}

static int find_motor(const EscProtoCtx *ctx, int gpio)
{
    for (int i = 0; i < ctx->count; i++) {
        if (ctx->gpios[i] == gpio)
            return i;
    }
    return -1;
}

/* 0 (stop) and values within [min, max] as they are, any other to the nearer
 * end. Returns 1 when it moved the value. */
static int s_clamp(EscProtoCtx *ctx, int *value)
{
    const int v = *value;
    if (v == 0 || (v >= ctx->proto->min && v <= ctx->max)) return 0;
    *value = v < ctx->proto->min ? ctx->proto->min : ctx->max;
    ctx->clamped++;
    return 1;
}

void esc_proto_set_dry_run(bool on)       { s_dry_run = on; }
void esc_proto_set_bidir(bool on)         { s_bidir = on; }
void esc_proto_set_dma_channel(int ch)    { s_dma_channel = ch; }
void esc_proto_set_sample_ns(double ns)   { s_sample_ns = (ns > 0) ? ns : 0.0; }
void esc_proto_set_frame_period_ns(uint32_t ns) { s_period_ns = ns; }

void esc_proto_set_over_range(double frac)
{
    s_over_range = frac > 0.0 ? (frac < ESC_OVER_RANGE_MAX ? frac : ESC_OVER_RANGE_MAX) : 0.0;
}

void esc_proto_set_wait_us(int us)
{
    s_wait_ns = (us > 0) ? us * 1000 : 0;
}

static int s_init_dshot(EscProtoCtx *ctx)
{
    if (s_period_ns) {
        fprintf(stderr, "esc_proto_init: a frame period is for the analog protocols, not %s\n",
                ctx->proto->name);
        return -1;
    }
    DshotConfig cfg = { .kbit = ctx->proto->kbit, .dry_run = s_dry_run,
                        .bidir = s_bidir, .wait_ns = s_wait_ns,
                        .dma_channel = s_dma_channel };
    if (dshot_init(ctx->gpios, ctx->count, &cfg) < 0) return -1;
    if (s_bidir) {
        DshotInfo info;
        dshot_get_info(&info);
        ctx->bidir = true;
        dshot_telem_timing(&ctx->timing, info.reply_sample_ps / 1000.0,
                           dshot_telem_bit_ns(ctx->proto->kbit));
        for (int i = 0; i < ctx->count; i++) {
            EscTelemetry *t = &ctx->telem[i];
            t->temperature_c = t->voltage_cv = t->current_a = -1;
            t->stress = t->status = t->debug1 = t->debug2 = -1;
        }
    }
    return 0;
}

static int s_init_analog(EscProtoCtx *ctx)
{
    if (s_bidir) {
        fprintf(stderr, "esc_proto_init: bidirectional is DShot only, not %s\n",
                ctx->proto->name);
        return -1;
    }
    AnalogConfig cfg = { .sample_ns    = s_sample_ns > 0 ? s_sample_ns : ctx->proto->sample_ns,
                         .max_width_ns = (uint32_t)ctx->max,
                         .period_ns    = s_period_ns,
                         .dry_run      = s_dry_run,
                         .dma_channel  = s_dma_channel };
    if (analog_init(ctx->gpios, ctx->count, &cfg) < 0) return -1;
    AnalogInfo info;
    analog_get_info(&info);
    double step_ns = info.sample_ps / 1000.0;
    printf("esc: %s %d-%d ns in %.3f ns steps (%.0f steps), frames %.2f us apart or more\n",
           ctx->proto->name, ctx->proto->min, ctx->max, step_ns,
           (ctx->max - ctx->proto->min) / step_ns, info.period_ns / 1000.0);
    return 0;
}

EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count)
{
    if (proto < 0 || proto >= ESC_PROTO_COUNT) {
        fprintf(stderr, "esc_proto_init: invalid protocol %d\n", proto);
        return NULL;
    }
    if (!gpios || count < 1 || count > ESC_MAX_MOTORS) {
        fprintf(stderr, "esc_proto_init: motor count must be 1-%d, got %d\n",
                ESC_MAX_MOTORS, count);
        return NULL;
    }
    if (s_active) {
        fprintf(stderr, "esc_proto_init: a context is already active\n");
        return NULL;
    }

    EscProtoCtx *ctx = calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;

    ctx->proto = &PROTO_TABLE[proto];
    ctx->max   = ctx->proto->max;
    if (!ctx->proto->digital)
        ctx->max += (int)((ctx->proto->max - ctx->proto->min) * s_over_range + 0.5);
    ctx->count = count;
    for (int i = 0; i < count; i++)
        ctx->gpios[i] = gpios[i];

    int rc = ctx->proto->digital ? s_init_dshot(ctx) : s_init_analog(ctx);
    if (rc < 0) {
        fprintf(stderr, "esc_proto_init: %s failed\n", ctx->proto->name);
        free(ctx);
        return NULL;
    }

    /* Pins low is not a frame. Start the line off with one stop, gone out
     * before init returns so that the first apply does not find it still
     * running. The spinning values only go out from esc_proto_apply(). */
    s_send_stop(ctx);
    s_wait_sent(ctx);
    s_active = ctx;
    return ctx;
}

void esc_proto_deinit(EscProtoCtx *ctx)
{
    if (!ctx) return;

    /* At least the stop pulse low between two stop pulses, and no sooner
     * than a frame allows. */
    int period_us = 1000;
    if (!ctx->proto->digital && 2 * (ctx->proto->min / 1000) > period_us)
        period_us = 2 * (ctx->proto->min / 1000);
    int frame_us = (int)(esc_proto_frame_ns(ctx) / 1000) + 1;
    if (frame_us > period_us) period_us = frame_us;
    for (int us = 0; us < SAFE_END_MILLIS * 1000; us += period_us) {
        s_send_stop(ctx);
        usleep((useconds_t)period_us);
    }
    if (ctx->proto->digital) dshot_exit();
    else                     analog_exit();

    if (s_active == ctx) s_active = NULL;
    free(ctx);
}

int esc_proto_set(EscProtoCtx *ctx, int gpio, int value)
{
    if (!ctx) return -1;
    int idx = find_motor(ctx, gpio);
    if (idx < 0) return -1;
    int rc = s_clamp(ctx, &value);
    ctx->current[idx] = value;
    return rc;
}

int esc_proto_set_all(EscProtoCtx *ctx, int value)
{
    if (!ctx) return -1;
    int rc = s_clamp(ctx, &value);
    for (int i = 0; i < ctx->count; i++)
        ctx->current[i] = value;
    return rc;
}

void esc_proto_take_replies(EscProtoCtx *ctx)
{
    if (ctx && ctx->proto->digital && ctx->bidir) s_take_replies(ctx);
}

int esc_proto_apply(EscProtoCtx *ctx)
{
    if (!ctx) return -1;
    return s_send_kept(ctx, ctx->current);
}

int esc_proto_arm(EscProtoCtx *ctx)
{
    if (!ctx) return -1;

    memset(ctx->current, 0, sizeof(ctx->current));
    return s_send_kept(ctx, s_stop);
}

int esc_proto_stop(EscProtoCtx *ctx)
{
    if (!ctx) return -1;
    return s_send_kept(ctx, s_stop);
}

int esc_proto_command(EscProtoCtx *ctx, int motor_idx, int cmd)
{
    if (!ctx || !ctx->proto->digital || ctx->throttle_out) return -1;
    if (cmd < 1 || cmd > DSHOT_CMD_MAX || motor_idx < -1 || motor_idx >= ctx->count)
        return -1;
    if (ctx->keep.on) {
        ctx->keep.sent     = -1;
        ctx->keep.quiet_ns = smi_hw_now_ns();
    }
    uint32_t all = (1u << ctx->count) - 1;
    return s_send_command(ctx, motor_idx < 0 ? all : 1u << motor_idx, cmd);
}

/* Motors whose ESC has answered EDT on (off) since the counts in before[]. */
static int s_edt_answered(const EscProtoCtx *ctx, bool on, const uint32_t *before)
{
    const uint32_t *n = on ? ctx->edt_on_frames : ctx->edt_off_frames;
    int answered = 0;
    for (int m = 0; m < ctx->count; m++)
        if (n[m] != before[m]) answered++;
    return answered;
}

int esc_proto_edt(EscProtoCtx *ctx, bool on)
{
    if (!ctx || !ctx->proto->digital) return -1;

    uint32_t before[ESC_MAX_MOTORS];
    memcpy(before, on ? ctx->edt_on_frames : ctx->edt_off_frames, sizeof(before));

    /* The same command back to back: a frame in between would start the
     * ESC's count again. A skipped send put nothing on the wire. */
    const int cmd = on ? DSHOT_CMD_EDT_ON : DSHOT_CMD_EDT_OFF;
    for (int sent = 0, tries = 0; sent < CMD_REPEATS; ) {
        if (tries++ >= 2 * CMD_REPEATS) return -1;
        int rc = esc_proto_command(ctx, -1, cmd);
        if (rc < 0) return -1;
        if (rc == 0) sent++;
        usleep(CMD_GAP_US);
    }
    if (!ctx->bidir) return 0;

    /* Each send reads back the replies to the frame before. */
    for (int ms = 0; ms < ESC_EDT_ANSWER_MS; ms++) {
        if (s_edt_answered(ctx, on, before) == ctx->count) break;
        s_send_stop(ctx);
        usleep(1000);
    }
    return s_edt_answered(ctx, on, before);
}

int esc_proto_keep_edt(EscProtoCtx *ctx, bool on)
{
    if (!ctx || !ctx->bidir) return -1;
    EdtKeep *k = &ctx->keep;
    if (on == k->on) return 0;
    if (on) {
        memset(k, 0, sizeof(*k));
        for (int m = 0; m < ctx->count; m++) {
            k->replies[m]    = ctx->telem[m].replies;
            k->edt_frames[m] = ctx->edt_on_frames[m];
        }
        k->sent     = -1;
        k->quiet_ns = smi_hw_now_ns();
    }
    k->on = on;
    return 0;
}

int esc_proto_min_value(const EscProtoCtx *ctx)
{
    return ctx ? ctx->proto->min : -1;
}

int esc_proto_max_value(const EscProtoCtx *ctx)
{
    return ctx ? ctx->max : -1;
}

int esc_proto_motor_count(const EscProtoCtx *ctx)
{
    return ctx ? ctx->count : 0;
}

int esc_proto_current_value(const EscProtoCtx *ctx, int motor_idx)
{
    if (!ctx || motor_idx < 0 || motor_idx >= ctx->count) return -1;
    return ctx->current[motor_idx];
}

const char *esc_proto_name(EscProto proto)
{
    if (proto < 0 || proto >= ESC_PROTO_COUNT) return "(unknown)";
    return PROTO_TABLE[proto].name;
}

int esc_proto_from_name(const char *name)
{
    if (!name) return -1;
    for (int p = 0; p < ESC_PROTO_COUNT; p++) {
        if (strcasecmp(name, PROTO_TABLE[p].key) == 0)
            return p;
    }
    return -1;
}

int esc_proto_is_digital(const EscProtoCtx *ctx)
{
    return (ctx && ctx->proto->digital) ? 1 : 0;
}

uint32_t esc_proto_frame_ns(const EscProtoCtx *ctx)
{
    if (!ctx) return 0;
    if (ctx->proto->digital) {
        DshotInfo info;
        dshot_get_info(&info);
        return ctx->bidir ? info.cycle_ns : info.frame_ns;
    }
    AnalogInfo info;
    analog_get_info(&info);
    return info.frame_max_ns > info.period_ns ? info.frame_max_ns : info.period_ns;
}

uint32_t esc_proto_step_ps(const EscProtoCtx *ctx)
{
    if (!ctx || ctx->proto->digital) return 0;
    AnalogInfo info;
    analog_get_info(&info);
    return info.sample_ps;
}

void esc_proto_dump(const EscProtoCtx *ctx)
{
    if (!ctx) return;
    if (ctx->proto->digital) dshot_dump();
    else                     analog_dump();
    printf("esc: %s, %d motors, skipped frames %u, clamped values %u\n",
           ctx->proto->name, ctx->count, ctx->skipped, ctx->clamped);
    if (ctx->bidir)
        printf("esc: EDT kept %s, runs %u, sends held %u\n", ctx->keep.on ? "on" : "off",
               (unsigned)ctx->edt_runs, (unsigned)ctx->edt_held);
}

unsigned esc_proto_skipped(const EscProtoCtx *ctx)
{
    return ctx ? ctx->skipped : 0;
}

int esc_proto_is_bidir(const EscProtoCtx *ctx)
{
    return (ctx && ctx->bidir) ? 1 : 0;
}

uint32_t esc_proto_cycle_ns(const EscProtoCtx *ctx)
{
    if (!ctx || !ctx->bidir) return 0;
    DshotInfo info;
    dshot_get_info(&info);
    return info.cycle_ns;
}

void esc_proto_stats(const EscProtoCtx *ctx, EscProtoStats *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!ctx) return;
    out->skipped  = ctx->skipped;
    out->clamped  = ctx->clamped;
    out->edt_runs = ctx->edt_runs;
    out->edt_held = ctx->edt_held;
    if (ctx->proto->digital) {
        DshotInfo info;
        dshot_get_info(&info);
        out->sent        = info.sends;
        out->errors      = info.fifo_errors + info.dma_errors + info.stall_recover;
        out->waits       = info.waits;
        out->wait_max_ns = info.wait_max_ns;
        out->early_turns = info.early_turns;
    } else {
        AnalogInfo info;
        analog_get_info(&info);
        out->sent   = info.sends;
        out->errors = info.fifo_errors + info.dma_errors + info.stall_recover;
    }
}

int esc_proto_telemetry(const EscProtoCtx *ctx, int motor_idx, EscTelemetry *out)
{
    if (!ctx || !ctx->bidir || !out || motor_idx < 0 || motor_idx >= ctx->count)
        return -1;
    *out = ctx->telem[motor_idx];
    return 0;
}
