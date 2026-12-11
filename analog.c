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
#include <string.h>
#include "analog.h"
#include "smi_hw.h"

#define CB_MAX              256
#define SLOT_MAX            64
#define CB_WORDS_MAX        16380       /* a Lite channel moves under 64 KB a block */
#define PREFILL_MAX         60
#define REQW_MAX            48          /* 56 overflowed the FIFO */
#define PANICW              16
#define DMA_PRIO            15
#define FIFO_PROBE_MAX      256
#define FIFO_OVERFILL_MAX   8
#define WORD_NS_MIN         80.0        /* 12.5 M FIFO words a second */
#define NS_TOL              0.01        /* PLLD reads 750000023 Hz, not 750 MHz */
#define WIDTH_NS_LIMIT      50000000u
#define CAL_WORDS           40
#define CAL_RUNS            64
#define CAL_TRIES           256
#define SELFTEST_WORDS      1024
#define SELFTEST_RUNS       5
#define SELFTEST_TRIES      50
#define UNC_MAX_NS          1000.0

typedef struct {
    uint32_t ti, src, dst, len, stride, next, pad[2];
} DmaCb;

/* n FIFO words that are all the same */
typedef struct { uint32_t word, n; } Run;

static bool     s_initialized = false;
static int      s_count       = 0;
static int      s_gpios[ANALOG_MAX_MOTORS];
static uint32_t s_pin_bit[ANALOG_MAX_MOTORS];   /* bit within one SMI sample */
static uint32_t s_gpio_mask = 0;
static int      s_shift[4];                     /* sample k of a word -> bit position */
static uint32_t s_width_code = 0;
static uint32_t s_cs_base    = 0;               /* ENABLE | WRITE (| PXLDAT) */

static AnalogConfig s_cfg;
static AnalogInfo   s_info;
static SmiHw        s_hw;
static SmiDma       s_dmac;

static volatile DmaCb    *s_cb    = NULL;
static volatile uint32_t *s_slot  = NULL;       /* SLOT_MAX 16-byte blocks */
static volatile uint32_t *s_start = NULL;       /* SMI_CS with START, four times */
static int                s_ncb   = 0;
static int                s_nslot = 0;

static double   s_sample_ns  = 0.0;             /* one sample, unrounded */
static double   s_inv_sample = 0.0;
static double   s_tick_ns    = 1.0;
static double   s_stall_ns   = 0.0;             /* busy this long after a start = stalled */
static uint64_t s_kick       = 0;               /* counter right before the frame started */
static uint64_t s_started    = 0;               /* counter right after it */
static uint64_t s_last_send  = 0;               /* s_started of the last frame a send started */
static uint64_t s_period     = 0;               /* AnalogInfo.period_ns in counter ticks */
static double   s_limit_ns   = 0.0;             /* the frame just started is over by then */
static uint32_t s_last_samples = 0;
static bool     s_overhead_ok  = false;
static Run      s_runs[2 * ANALOG_MAX_MOTORS + 2];

static inline uint32_t s_rd(int off)             { return s_hw.smi[REG(off)]; }
static inline void     s_wr(int off, uint32_t v) { s_hw.smi[REG(off)] = v; }

static inline double s_since_ns(uint64_t t0)
{
    return (double)(smi_hw_ticks() - t0) * s_tick_ns;
}

static inline uint32_t s_bus(const volatile void *p)
{
    return smi_hw_bus(&s_dmac, p);
}

static void s_pins_plain_low(void)
{
    if (!s_cfg.dry_run) smi_hw_pins_plain_low(&s_hw, s_gpios, s_count);
}

static void s_dump_regs(const char *label)
{
    fprintf(stderr, "analog: %s  CS=0x%08X L=%u DSW0=0x%08X DMC=0x%08X FD=0x%08X "
            "CM_CTL=0x%08X CM_DIV=0x%08X", label,
            (unsigned)s_rd(SMI_CS), (unsigned)s_rd(SMI_L), (unsigned)s_rd(SMI_DSW0),
            (unsigned)s_rd(SMI_DMC), (unsigned)s_rd(SMI_FD),
            (unsigned)s_hw.cm[REG(CM_SMICTL)], (unsigned)s_hw.cm[REG(CM_SMIDIV)]);
    if (s_dmac.ch)
        fprintf(stderr, "  DMA CS=0x%08X CONBLK=0x%08X DEBUG=0x%08X",
                (unsigned)s_dmac.ch[REG(DMA_CS)], (unsigned)s_dmac.ch[REG(DMA_CONBLK_AD)],
                (unsigned)s_dmac.ch[REG(DMA_DEBUG)]);
    fprintf(stderr, "\n");
}

/* =========================================================================
 * Timing
 * ========================================================================= */
/* The SMI clock divider and cycle length in clocks that come nearest to
 * want_ns without going below floor_ns. Slower clocks win ties. */
static int s_solve(double want_ns, double floor_ns, int *divi, int *clocks, double *got_ns)
{
    double pll_ns = 1e9 / (double)s_info.plld_hz;
    double best   = -1.0;
    for (int d = SMI_DIVI_MAX; d >= SMI_DIVI_MIN; d--) {
        for (int n = 3; n <= SMI_CYCLE_MAX; n++) {
            double got = n * d * pll_ns;
            if (got < floor_ns - NS_TOL) continue;
            double err = got - want_ns;
            if (err < 0) err = -err;
            if (best < 0 || err < best - 1e-6) {
                best    = err;
                *divi   = d;
                *clocks = n;
                *got_ns = got;
            }
        }
    }
    return best < 0 ? -1 : 0;
}

/* =========================================================================
 * Frames
 * ========================================================================= */
static inline uint32_t s_rep(uint32_t pattern)
{
    uint32_t w = 0;
    for (int k = 0; k < s_info.samples_per_word; k++) w |= pattern << s_shift[k];
    return w;
}

/* A frame as runs of identical FIFO words: each pin high from sample 0 until
 * its width in samples, then low. The frame ends with the word that holds
 * the end of the longest pulse, so its last sample is low. A word that some
 * pulse ends inside is a run of its own. Returns the number of runs. */
static int s_build_runs(const uint32_t *w, uint32_t *words)
{
    const uint32_t spw = (uint32_t)s_info.samples_per_word;
    uint32_t high = 0, wmax = 0;
    for (int m = 0; m < s_count; m++) {
        if (w[m]) high |= s_pin_bit[m];
        if (w[m] > wmax) wmax = w[m];
    }
    uint32_t total = wmax / spw + 1;
    uint32_t at = 0;
    int nr = 0;
    while (at < total) {
        if (!high) {
            s_runs[nr++] = (Run){ 0, total - at };
            break;
        }
        uint32_t b = UINT32_MAX;            /* the next pulse to end */
        for (int m = 0; m < s_count; m++)
            if ((high & s_pin_bit[m]) && w[m] < b) b = w[m];
        uint32_t bw = b / spw;
        if (bw > at) {
            s_runs[nr++] = (Run){ s_rep(high), bw - at };
            at = bw;
        }
        uint32_t edge = b;
        if (b % spw) {
            uint32_t word = 0;
            for (uint32_t j = 0; j < spw; j++) {
                uint32_t s = bw * spw + j, p = 0;
                for (int m = 0; m < s_count; m++)
                    if ((high & s_pin_bit[m]) && w[m] > s) p |= s_pin_bit[m];
                word |= p << s_shift[j];
            }
            s_runs[nr++] = (Run){ word, 1 };
            at   = bw + 1;
            edge = at * spw;
        }
        for (int m = 0; m < s_count; m++)
            if (w[m] <= edge) high &= ~s_pin_bit[m];
    }
    *words = total;
    return nr;
}

/* Program the transfer count. SMI_L is a setup register: written while the
 * block is enabled it raises SETERR, so the block is disabled around the
 * write, which also empties the FIFO. WRITE stays set throughout: dropping
 * it turns the data pins around. */
static void s_set_len(uint32_t samples)
{
    s_wr(SMI_CS, s_cs_base & ~SMI_CS_ENABLE);
    uint64_t t0 = smi_hw_ticks();
    for (;;) {
        double t = s_since_ns(t0);
        if (!(s_rd(SMI_CS) & (SMI_CS_ENABLE | SMI_CS_ACTIVE))) break;
        if (t > 100000.0) break;
    }
    s_wr(SMI_L, samples);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
}

static void s_cb_add(uint32_t ti, uint32_t src, uint32_t dst, uint32_t len)
{
    volatile DmaCb *c = &s_cb[s_ncb];
    c->ti = ti;
    c->src = src;
    c->dst = dst;
    c->len = len;
    c->stride = 0;
    c->next = 0;
    if (s_ncb > 0) s_cb[s_ncb - 1].next = s_bus(c);
    s_ncb++;
}

/* A memory source that does not advance is read as its whole 16-byte block,
 * one word after another, so the run's word fills the block. 128-bit reads:
 * a BCM2837 reading 32 bits brings in only the 8 bytes around the address
 * and the rest of the block is junk. No bursts, which read past the block. */
static void s_cb_run(uint32_t word, uint32_t n)
{
    volatile uint32_t *slot = s_slot + 4 * s_nslot++;
    slot[0] = word;
    slot[1] = word;
    slot[2] = word;
    slot[3] = word;
    const uint32_t ti  = DMA_TI_DEST_DREQ | DMA_TI_PERMAP(DREQ_SMI) | DMA_TI_SRC_WIDTH;
    const uint32_t dst = BUS_PERIPH + OFS_SMI + SMI_D;
    while (n > 0) {
        uint32_t k = (n > CB_WORDS_MAX) ? CB_WORDS_MAX : n;
        s_cb_add(ti, s_bus(slot), dst, k * 4);
        n -= k;
    }
}

/* Put a frame out. The CPU puts its first words into the FIFO, which holds
 * them until START. The chain writes START itself, so the SMI starts only
 * once the DMA runs, and then the rest of the words as the SMI asks for them.
 * The SMI and the DMA must be idle. */
static void s_kick_frame(const Run *runs, int nr, uint32_t words)
{
    const uint32_t spw = (uint32_t)s_info.samples_per_word;
    uint32_t pre = (words < (uint32_t)s_info.prefill_words) ? words
                                                            : (uint32_t)s_info.prefill_words;
    s_set_len(words * spw);
    s_ncb   = 0;
    s_nslot = 0;
    s_cb_add(DMA_TI_WAIT_RESP | DMA_TI_NO_WIDE, s_bus(s_start),
             BUS_PERIPH + OFS_SMI + SMI_CS, 4);
    for (int r = 0; r < nr; r++) {
        uint32_t n = runs[r].n;
        for (; pre > 0 && n > 0; pre--, n--)
            s_wr(SMI_D, runs[r].word);
        if (n) s_cb_run(runs[r].word, n);
    }
    if (s_ncb > s_info.cbs_max) s_info.cbs_max = s_ncb;
    s_last_samples = words * spw;
    s_limit_ns     = 4.0 * s_last_samples * s_sample_ns + 100000.0;

    smi_hw_dma_wmb();
    s_kick = smi_hw_ticks();
    s_dmac.ch[REG(DMA_CS)] = DMA_CS_END;
    s_dmac.ch[REG(DMA_CONBLK_AD)] = s_bus(&s_cb[0]);
    s_dmac.ch[REG(DMA_CS)] = DMA_CS_ACTIVE | DMA_CS_PRIO(DMA_PRIO) |
                             DMA_CS_PANIC(DMA_PRIO) | DMA_CS_WAIT_WR;
    s_started = smi_hw_ticks();
}

/* Whether the DMA or the SMI has anything left of the frame. Once the chain
 * has ended every word is in the FIFO. */
static inline bool s_busy(void)
{
    if (s_dmac.ch[REG(DMA_CS)] & DMA_CS_ACTIVE) return true;
    uint32_t cs = s_rd(SMI_CS);
    return (cs & SMI_CS_ACTIVE) || !(cs & SMI_CS_TXE);
}

/* Whether the last frame a send started began less than the period ago.
 * Counted from the read after its start, so a frame whose start was
 * preempted only holds the next one back longer. */
static inline bool s_held(void)
{
    return smi_hw_ticks() - s_last_send < s_period;
}

/* Abort what is stuck and leave one low word on the data lines. */
static void s_recover(void)
{
    smi_hw_dma_reset(&s_dmac);
    s_set_len((uint32_t)s_info.samples_per_word);
    s_wr(SMI_D, 0);
    s_wr(SMI_CS, s_cs_base | SMI_CS_START);
    s_started = smi_hw_ticks();
}

/* Count what the last frame left flagged. s_set_len clears the SMI's flags. */
static void s_take_errors(void)
{
    if (s_dmac.ch[REG(DMA_CS)] & DMA_CS_ERROR) {
        s_info.dma_errors++;
        smi_hw_dma_reset(&s_dmac);
    }
    if (s_rd(SMI_CS) & SMI_CS_ERRORS) s_info.fifo_errors++;
}

/* =========================================================================
 * Timing a frame on SMI_CS ACTIVE
 *
 * Every read of SMI_CS is followed by one of the counter, so read i lies
 * between counter reads i-1 and i, and a change first seen on read i lies
 * between counter reads i-2 and i: dated at the middle, +- half of that.
 * Before the chain was started the SMI cannot have begun. Whether the frame
 * is overdue counts from the read after the start: a preemption before the
 * start only makes the frame begin late.
 * ========================================================================= */
static int s_poll_active(double *act_ns, double *unc_ns)
{
    const uint64_t limit = (uint64_t)(s_limit_ns / s_tick_ns);
    uint64_t prev = s_started, tb_next = s_kick;
    uint64_t rise = 0, rise_span = 0;
    bool seen = false;
    for (;;) {
        uint32_t cs     = s_rd(SMI_CS);
        uint64_t t      = smi_hw_ticks();
        uint64_t before = prev;             /* read just before cs */
        uint64_t tb     = tb_next;
        tb_next = before;
        prev    = t;
        if (cs & SMI_CS_ACTIVE) {
            if (!seen) {
                rise      = tb + (t - tb) / 2;
                rise_span = t - tb;
                seen      = true;
            }
        } else if (seen) {
            uint32_t again = s_rd(SMI_CS);
            /* ENABLE clear or ACTIVE back on: not the end */
            if (!(cs & SMI_CS_ENABLE) || (again & SMI_CS_ACTIVE)) return 1;
            *act_ns = (double)(tb + (t - tb) / 2 - rise) * s_tick_ns;
            *unc_ns = (double)(rise_span + (t - tb)) * s_tick_ns / 2.0;
            return (*unc_ns <= UNC_MAX_NS) ? 0 : 1;
        } else if (cs & SMI_CS_TXE) {
            /* The FIFO holds the CPU's words until START: empty and idle
             * before ACTIVE was seen means the frame came and went. */
            return 1;
        }
        /* Judged on the counter read before cs: a preemption between cs
         * and t would pair a stale status with a late time. */
        if (before - s_started > limit) return -1;
    }
}

/* The chain ended without an error and the SMI took every word. */
static int s_end_ok(void)
{
    uint64_t t0 = smi_hw_ticks();
    while ((s_dmac.ch[REG(DMA_CS)] & DMA_CS_ACTIVE) && s_since_ns(t0) < 200000.0)
        ;
    uint32_t dcs = s_dmac.ch[REG(DMA_CS)];
    uint32_t cs  = s_rd(SMI_CS);
    uint32_t fd  = s_rd(SMI_FD) & SMI_FD_FCNT_MASK;
    bool ok = !(dcs & (DMA_CS_ACTIVE | DMA_CS_ERROR)) &&
              !(cs & SMI_CS_ERRORS) && (cs & SMI_CS_TXE) && fd == 0;
    return ok ? 0 : -1;
}

/* =========================================================================
 * Send
 * ========================================================================= */
bool analog_busy(void)
{
    return s_initialized && (s_busy() || s_held());
}

int analog_send(const uint32_t *width_ns)
{
    if (!s_initialized || !width_ns) return -1;

    uint32_t w[ANALOG_MAX_MOTORS];
    for (int m = 0; m < s_count; m++) {
        if (width_ns[m] > s_cfg.max_width_ns) return -1;
        w[m] = (uint32_t)(width_ns[m] * s_inv_sample + 0.5);
    }

    if (s_busy() || s_held()) {
        s_info.busy_skips++;
        /* Busy long past a frame time means the chain or the SMI is stuck.
         * Counted from the read after the start, and the status read again
         * after the clock, so that a preemption cannot make a frame that
         * began late, or has since finished, look stuck. */
        if (s_since_ns(s_started) > s_stall_ns && s_busy()) {
            s_info.stall_recover++;
            s_recover();
        }
        return -2;
    }
    s_take_errors();

    uint32_t words = 0;
    int nr = s_build_runs(w, &words);
    s_kick_frame(s_runs, nr, words);
    s_last_send = s_started;
    s_info.sends++;
    return 0;
}

int analog_time_frame(AnalogFrameTime *t)
{
    if (!s_initialized || !t) return -1;
    memset(t, 0, sizeof(*t));
    t->samples = s_last_samples;

    double act = 0.0, unc = 0.0;
    int rc = s_poll_active(&act, &unc);
    if (rc < 0 || s_end_ok() < 0) return -1;
    if (rc > 0 || !s_overhead_ok) return 1;
    t->active_ns  = act;
    t->unc_ns     = unc;
    t->stretch_ns = act - s_last_samples * s_sample_ns - s_info.overhead_ns;
    return 0;
}

uint32_t analog_read_pins(void)
{
    return s_hw.gpio ? s_hw.gpio[REG(GPLEV0)] : 0;
}

/* =========================================================================
 * Init-time checks
 * ========================================================================= */
/* How many words the FIFO takes before TXD drops, and before it flags an
 * overflow. */
static int s_probe_fifo(void)
{
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (!(s_rd(SMI_CS) & SMI_CS_TXE)) {
        s_dump_regs("FIFO not empty after CLEAR");
        return -1;
    }
    int n = 0;
    while (n < FIFO_PROBE_MAX && (s_rd(SMI_CS) & SMI_CS_TXD)) {
        s_wr(SMI_D, 0);
        n++;
    }
    if (n == 0 || n >= FIFO_PROBE_MAX) {
        s_dump_regs(n == 0 ? "FIFO takes no data" : "FIFO never reports full");
        return -1;
    }
    int cap = n;
    while (cap < n + FIFO_OVERFILL_MAX) {
        s_wr(SMI_D, 0);
        if (s_rd(SMI_CS) & SMI_CS_AFERR) break;
        cap++;
    }
    if (cap == n + FIFO_OVERFILL_MAX) cap = n;

    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (!(s_rd(SMI_CS) & SMI_CS_TXE)) {
        s_dump_regs("FIFO not empty after CLEAR");
        return -1;
    }
    s_info.fifo_words    = n;
    s_info.fifo_capacity = cap;
    return 0;
}

/* The words the CPU puts in before START have to stay in the FIFO, or the
 * first of them reach the pins before the chain runs. */
static int s_check_hold(void)
{
    int n = s_info.prefill_words;
    s_set_len((uint32_t)(n * s_info.samples_per_word));
    for (int i = 0; i < n; i++)
        s_wr(SMI_D, 0);
    smi_hw_busy_wait_ns(20000LL + (int64_t)(2.0 * n * s_info.samples_per_word * s_sample_ns));

    uint32_t cs  = s_rd(SMI_CS);
    int      cnt = (int)(s_rd(SMI_FD) & SMI_FD_FCNT_MASK);
    bool     ok  = !(cs & SMI_CS_ACTIVE) && !(cs & SMI_CS_TXE) && cnt == n;
    if (!ok) s_dump_regs("FIFO drains before START");
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    return ok ? 0 : -1;
}

static int s_cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x < y) ? -1 : (x > y);
}

/* The SMI's own ACTIVE time beyond samples x sample time, on frames whose
 * words all go into the FIFO before START: nothing can starve them. */
static int s_calibrate(void)
{
    static double v[CAL_RUNS];
    uint32_t words = (s_info.prefill_words < CAL_WORDS) ? (uint32_t)s_info.prefill_words
                                                        : CAL_WORDS;
    Run run = { 0, words };
    int n = 0;
    for (int k = 0; k < CAL_TRIES && n < CAL_RUNS; k++) {
        s_kick_frame(&run, 1, words);
        double act = 0.0, unc = 0.0;
        int rc = s_poll_active(&act, &unc);
        if (rc < 0 || s_end_ok() < 0) {
            s_dump_regs("a FIFO-only frame did not end cleanly");
            return -1;
        }
        if (rc == 0) v[n++] = act - s_last_samples * s_sample_ns;
    }
    if (n < CAL_RUNS / 8) {
        fprintf(stderr, "analog: ! the SMI's ACTIVE flag was timed on only %d of %d "
                "frames: analog_time_frame() is off\n", n, CAL_TRIES);
        s_overhead_ok = false;
        return 0;
    }
    qsort(v, (size_t)n, sizeof(double), s_cmp_double);
    s_info.overhead_ns = (int32_t)(v[n / 2] + (v[n / 2] < 0 ? -0.5 : 0.5));
    s_overhead_ok = true;
    return 0;
}

/* A frame of SELFTEST_WORDS low words fed by the DMA: the chain has to run,
 * the SMI has to take every word, and the frame has to last what the clock
 * is believed to make of it. A pulse width can be no more right than that. */
static int s_selftest(void)
{
    Run run = { 0, SELFTEST_WORDS };
    double best = 0.0;
    int good = 0;
    for (int k = 0; k < SELFTEST_TRIES && good < SELFTEST_RUNS; k++) {
        s_kick_frame(&run, 1, SELFTEST_WORDS);
        double act = 0.0, unc = 0.0;
        int rc = s_poll_active(&act, &unc);
        if (rc < 0 || s_end_ok() < 0) {
            s_dump_regs(rc < 0 ? "self-test frame never ended"
                               : "self-test frame left a word, or the chain an error");
            return -1;
        }
        if (rc > 0) continue;
        double extra = act - s_last_samples * s_sample_ns;
        if (good == 0 || extra < best) best = extra;
        good++;
    }
    if (good == 0) {
        fprintf(stderr, "analog: the self-test frame could not be timed in %d tries "
                "(run with real-time priority or less load)\n", SELFTEST_TRIES);
        return -1;
    }
    double expect = s_last_samples * s_sample_ns;
    double tol    = expect / 10.0 + 3000.0;
    if (best > tol || best < -tol) {
        fprintf(stderr, "analog: a self-test frame of %.0f ns took %.0f ns: the SMI "
                "clock is not what was assumed (PLLD %u Hz)\n",
                expect, expect + best, (unsigned)s_info.plld_hz);
        return -1;
    }
    s_info.selftest_ns = (int32_t)(best - (s_overhead_ok ? s_info.overhead_ns : 0));
    return 0;
}

static void s_teardown(void)
{
    smi_hw_dma_close(&s_dmac);
    if (s_hw.smi) {
        s_wr(SMI_DMC, 0);
        s_wr(SMI_CS, 0);
    }
    if (s_hw.cm)
        smi_hw_clock_stop(&s_hw);
    smi_hw_close(&s_hw);
}

static int s_fail(void)
{
    s_pins_plain_low();
    s_teardown();
    return -1;
}

/* =========================================================================
 * Public init / exit
 * ========================================================================= */
int analog_init(const int *gpios, int count, const AnalogConfig *cfg)
{
    if (s_initialized) {
        fprintf(stderr, "analog_init: already initialised: analog_exit() first\n");
        return -1;
    }
    if (!gpios || !cfg || count < 1 || count > ANALOG_MAX_MOTORS) {
        fprintf(stderr, "analog_init: motor count 1-%d, got %d\n", ANALOG_MAX_MOTORS, count);
        return -1;
    }
    s_cfg = *cfg;
#ifdef NO_DRIVE
    s_cfg.dry_run = true;
#endif
    memset(&s_info, 0, sizeof(s_info));
    if (!(s_cfg.sample_ns > 0.0)) {
        fprintf(stderr, "analog_init: sample time must be above 0 ns\n");
        return -1;
    }
    if (s_cfg.max_width_ns == 0 || s_cfg.max_width_ns > WIDTH_NS_LIMIT) {
        fprintf(stderr, "analog_init: the longest width must be 1-%u ns, got %u\n",
                WIDTH_NS_LIMIT, (unsigned)s_cfg.max_width_ns);
        return -1;
    }

    int gpio_max = 0;
    s_count     = count;
    s_gpio_mask = 0;
    for (int i = 0; i < count; i++) {
        int g = gpios[i];
        if (g < SMI_GPIO_MIN || g > SMI_GPIO_MAX) {
            fprintf(stderr, "analog_init: GPIO %d is not an SMI data pin (GPIO %d-%d)\n",
                    g, SMI_GPIO_MIN, SMI_GPIO_MAX);
            return -1;
        }
        if (s_gpio_mask & (1u << g)) {
            fprintf(stderr, "analog_init: GPIO %d given twice\n", g);
            return -1;
        }
        s_gpios[i]   = g;
        s_pin_bit[i] = 1u << (g - SMI_GPIO_MIN);
        s_gpio_mask |= 1u << g;
        if (g > gpio_max) gpio_max = g;
    }

    /* Sample order inside a FIFO word. 16 bit: low half first. 8 bit: bytes
     * 1, 0, 3, 2. 18 bit is not packed. */
    if (gpio_max <= SMI_GPIO_MIN + 7) {
        s_info.width = 8;
        s_width_code = SMI_WIDTH_CODE_8;
        s_info.samples_per_word = 4;
        s_shift[0] = 8; s_shift[1] = 0; s_shift[2] = 24; s_shift[3] = 16;
    } else if (gpio_max <= SMI_GPIO_MIN + 15) {
        s_info.width = 16;
        s_width_code = SMI_WIDTH_CODE_16;
        s_info.samples_per_word = 2;
        s_shift[0] = 0; s_shift[1] = 16;
    } else {
        s_info.width = 18;
        s_width_code = SMI_WIDTH_CODE_18;
        s_info.samples_per_word = 1;
        s_shift[0] = 0;
    }
    s_cs_base = SMI_CS_ENABLE | SMI_CS_WRITE |
                (s_info.samples_per_word > 1 ? SMI_CS_PXLDAT : 0);
    s_tick_ns = smi_hw_tick_ns();

    if (smi_hw_open(&s_hw, s_cfg.dry_run ? 0 : s_gpio_mask, "analog_init") < 0) return -1;
    s_info.periph_base = s_hw.periph_base;
    s_info.plld_hz     = s_hw.plld_hz;
    if (smi_hw_dma_open(&s_dmac, &s_hw, s_cfg.dma_channel, "analog") < 0) {
        s_teardown();
        return -1;
    }
    s_info.dma_channel = s_dmac.channel;
    s_info.dma_lite    = s_dmac.lite;
    s_cb    = (volatile DmaCb *)s_dmac.mine;
    s_slot  = (volatile uint32_t *)(s_dmac.mine + CB_MAX * sizeof(DmaCb));
    s_start = s_slot + 4 * SLOT_MAX;
    for (int i = 0; i < 4; i++) s_start[i] = s_cs_base | SMI_CS_START;

    /* The pins idle low as plain outputs until the SMI is known to work. */
    s_pins_plain_low();

    double floor_ns = s_cfg.allow_fast ? 0.0 : WORD_NS_MIN / s_info.samples_per_word;
    int clocks = 0;
    if (s_solve(s_cfg.sample_ns, floor_ns, &s_info.clk_divi, &clocks, &s_sample_ns) < 0) {
        fprintf(stderr, "analog: no SMI timing near %.2f ns a sample (PLLD %u Hz)\n",
                s_cfg.sample_ns, (unsigned)s_info.plld_hz);
        return s_fail();
    }
    if (s_sample_ns * s_info.samples_per_word < WORD_NS_MIN - NS_TOL)
        fprintf(stderr, "analog: ! %.1f ns a FIFO word is faster than the DMA was shown to "
                "keep up with under memory load (%.0f ns): pulses may come out longer\n",
                s_sample_ns * s_info.samples_per_word, WORD_NS_MIN);
    s_inv_sample = 1.0 / s_sample_ns;
    s_info.setup  = clocks / 4;
    if (s_info.setup < 1) s_info.setup = 1;
    s_info.hold   = s_info.setup;
    s_info.strobe = clocks - s_info.setup - s_info.hold;
    s_info.sample_ps   = (uint32_t)(s_sample_ns * 1000.0 + 0.5);
    s_info.max_samples = (uint32_t)(s_cfg.max_width_ns * s_inv_sample + 0.5);
    uint32_t words_max = s_info.max_samples / (uint32_t)s_info.samples_per_word + 1;
    s_info.frame_max_ns = (uint32_t)(words_max * s_info.samples_per_word * s_sample_ns + 0.5);
    s_stall_ns = 4.0 * s_info.frame_max_ns + 100000.0;
    s_info.period_ns = s_cfg.period_ns ? s_cfg.period_ns : s_cfg.max_width_ns;
    s_period = (uint64_t)(s_info.period_ns / s_tick_ns);
    if (s_period * s_tick_ns < s_info.period_ns) s_period++;
    if (1 + (2 * count + 1) + (int)(words_max / CB_WORDS_MAX) + 1 > CB_MAX) {
        fprintf(stderr, "analog: widths up to %u ns at %.2f ns a sample take more than "
                "%d DMA control blocks\n", (unsigned)s_cfg.max_width_ns, s_sample_ns, CB_MAX);
        return s_fail();
    }

    s_wr(SMI_CS, 0);
    s_wr(SMI_DCS, 0);
    s_wr(SMI_DMC, 0);
    if (smi_hw_clock_start(&s_hw, s_info.clk_divi, "analog") < 0) return s_fail();
    uint32_t ds = (s_width_code << SMI_DS_WIDTH_SHIFT) |
                  ((uint32_t)s_info.setup << SMI_DS_SETUP_SHIFT) |
                  ((uint32_t)s_info.hold  << SMI_DS_HOLD_SHIFT) |
                  (uint32_t)s_info.strobe;
    s_wr(SMI_A, 0);
    s_wr(SMI_DSR0, ds);
    s_wr(SMI_DSW0, ds);
    s_wr(SMI_L, (uint32_t)s_info.samples_per_word);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (s_rd(SMI_CS) & SMI_CS_SETERR) {
        s_dump_regs("settings were not accepted (SETERR)");
        return s_fail();
    }
    if (s_probe_fifo() < 0) return s_fail();

    s_info.prefill_words = (s_info.fifo_words < PREFILL_MAX) ? s_info.fifo_words : PREFILL_MAX;
    s_info.reqw = (s_info.fifo_capacity - 16 < REQW_MAX) ? s_info.fifo_capacity - 16 : REQW_MAX;
    if (s_info.reqw < 1) {
        fprintf(stderr, "analog: a FIFO of %d words is too small\n", s_info.fifo_capacity);
        return s_fail();
    }
    s_wr(SMI_CS, s_cs_base & ~SMI_CS_ENABLE);
    s_wr(SMI_DMC, SMI_DMC_DMAEN |
                  (1u << SMI_DMC_PANICR_SHIFT) | (1u << SMI_DMC_REQR_SHIFT) |
                  ((uint32_t)PANICW << SMI_DMC_PANICW_SHIFT) | (uint32_t)s_info.reqw);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);

    if (s_check_hold() < 0) return s_fail();
    if (s_calibrate() < 0) return s_fail();
    if (s_selftest() < 0) return s_fail();

    /* The self-test left a low sample on the data lines. */
    if (!s_cfg.dry_run) {
        for (int i = 0; i < s_count; i++)
            smi_hw_gpio_fsel(&s_hw, s_gpios[i], GPIO_FSEL_ALT1);
    }
    s_last_send   = smi_hw_ticks() - s_period;
    s_initialized = true;

    printf("analog: init OK  width %d (%d/word)  sample %u.%03u ns  (PLLD %u MHz / %d x %d: "
           "setup %d strobe %d hold %d)\n"
           "  widths up to %u ns = %u samples, frame up to %u ns, period %u ns; FIFO %d words "
           "(TXD drops at %d), CPU prefill %d, REQW %d\n"
           "  DMA channel %d%s; SMI overhead %d ns; self-test frame %+d ns\n",
           s_info.width, s_info.samples_per_word,
           (unsigned)(s_info.sample_ps / 1000), (unsigned)(s_info.sample_ps % 1000),
           (unsigned)(s_info.plld_hz / 1000000u), s_info.clk_divi, clocks,
           s_info.setup, s_info.strobe, s_info.hold,
           (unsigned)s_cfg.max_width_ns, (unsigned)s_info.max_samples,
           (unsigned)s_info.frame_max_ns, (unsigned)s_info.period_ns,
           s_info.fifo_capacity, s_info.fifo_words,
           s_info.prefill_words, s_info.reqw, s_info.dma_channel,
           s_info.dma_lite ? " (Lite)" : "", (int)s_info.overhead_ns, (int)s_info.selftest_ns);
    if (s_cfg.dry_run) {
        printf("  dry run: pins not switched, nothing reaches the header\n");
    } else {
        printf("  pins:");
        for (int i = 0; i < s_count; i++)
            printf(" GPIO%d=SD%d", s_gpios[i], s_gpios[i] - SMI_GPIO_MIN);
        printf("\n");
    }
    return 0;
}

void analog_exit(void)
{
    if (!s_initialized) return;
    uint64_t t0 = smi_hw_ticks();
    while (s_busy() && s_since_ns(t0) < 2.0 * s_stall_ns)
        ;
    s_pins_plain_low();
    s_teardown();
    s_initialized = false;
    s_count = 0;
}

void analog_get_info(AnalogInfo *info)
{
    if (info) *info = s_info;
}

void analog_dump(void)
{
    if (!s_hw.smi) {
        printf("analog_dump: not initialized\n");
        return;
    }
    uint32_t cs = s_rd(SMI_CS);
    uint32_t fd = s_rd(SMI_FD);
    printf("---- analog dump ----\n");
    printf("SMI_CS=0x%08X  enable=%d write=%d pxldat=%d active=%d done=%d "
           "txe=%d txd=%d aferr=%d seterr=%d\n",
           (unsigned)cs, !!(cs & SMI_CS_ENABLE), !!(cs & SMI_CS_WRITE),
           !!(cs & SMI_CS_PXLDAT), !!(cs & SMI_CS_ACTIVE), !!(cs & SMI_CS_DONE),
           !!(cs & SMI_CS_TXE), !!(cs & SMI_CS_TXD),
           !!(cs & SMI_CS_AFERR), !!(cs & SMI_CS_SETERR));
    printf("SMI_L=%u  SMI_DSW0=0x%08X  SMI_DMC=0x%08X  SMI_FD=0x%08X (count=%u)\n",
           (unsigned)s_rd(SMI_L), (unsigned)s_rd(SMI_DSW0), (unsigned)s_rd(SMI_DMC),
           (unsigned)fd, (unsigned)(fd & SMI_FD_FCNT_MASK));
    printf("CM_SMICTL=0x%08X(BUSY=%d)  CM_SMIDIV=0x%08X(DIVI=%u)\n",
           (unsigned)s_hw.cm[REG(CM_SMICTL)], !!(s_hw.cm[REG(CM_SMICTL)] & CM_BUSY),
           (unsigned)s_hw.cm[REG(CM_SMIDIV)],
           (unsigned)((s_hw.cm[REG(CM_SMIDIV)] >> 12) & 0xFu));
    if (s_dmac.ch)
        printf("DMA ch %d: CS=0x%08X CONBLK=0x%08X DEBUG=0x%08X\n", s_dmac.channel,
               (unsigned)s_dmac.ch[REG(DMA_CS)], (unsigned)s_dmac.ch[REG(DMA_CONBLK_AD)],
               (unsigned)s_dmac.ch[REG(DMA_DEBUG)]);
    printf("sends=%u busy_skips=%u dma_errors=%u fifo_errors=%u stall_recover=%u "
           "cbs_max=%d\n",
           (unsigned)s_info.sends, (unsigned)s_info.busy_skips, (unsigned)s_info.dma_errors,
           (unsigned)s_info.fifo_errors, (unsigned)s_info.stall_recover, s_info.cbs_max);
    printf("---------------------\n");
}
