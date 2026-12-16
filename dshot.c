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
#include "dshot.h"
#include "smi_hw.h"

#define DSHOT_BITS              16
#define MAX_WORDS               (DSHOT_BITS * 8)
#define FIFO_PROBE_MAX          256
#define FIFO_OVERFILL_MAX       8
#define SELFTEST_RUNS           5
#define SELFTEST_TRIES          50
#define SELFTEST_POLL_GAP_NS    20000LL

static bool     s_initialized = false;
static int      s_count       = 0;
static int      s_gpios[DSHOT_MAX_MOTORS];
static uint32_t s_pin_bit[DSHOT_MAX_MOTORS];   /* bit within one SMI sample */
static uint32_t s_all_bits  = 0;
static int8_t   s_motor_of_bit[32];                /* SMI sample bit -> motor */
static uint32_t s_gpio_mask = 0;                   /* same pins as a bank0 mask */

static DshotConfig s_cfg;
static DshotInfo   s_info;

static SmiHw     s_hw;
static uint32_t  s_width_code = 0;
static uint32_t  s_cs_base = 0;        /* ENABLE | WRITE (| PXLDAT) */
static uint32_t  s_cs_read = 0;        /* ENABLE (| PXLDAT): pins are inputs */
static int64_t   s_last_start_ns = 0;
static int64_t   s_stall_ns = 0;       /* busy this long after a start = stalled */

/* Bidirectional: whether a reply window is waiting to be collected. */
static bool      s_reading = false;
static int64_t   s_read_stall_ns = 0;
/* Bidirectional: a collect found the cycle still running, so its window is
 * wanted. A send that finds that cycle ended since leaves the window in its
 * buffer for the next collect, and starts the other chain, which samples
 * into the other buffer: the send itself touches neither. */
static bool      s_wanted = false;
static int       s_kept   = -1;        /* the chain whose window waits for collect, -1 none */

/* Bidirectional: a chain of DMA control blocks per frame, in uncached
 * memory. There are two, alike but for the buffers they store into. */
typedef struct {
    uint32_t ti, src, dst, len, stride, next, pad[2];
} DmaCb;

enum {
    RV_W_DISABLE, RV_W_ENABLE, RV_W_START,
    RV_R_DISABLE, RV_R_LEN, RV_R_ENABLE, RV_R_START,
    RV_IDLE_LEN,
    RV_COUNT
};

static SmiDma             s_dmac;
static volatile uint32_t *s_dma_ch  = NULL;     /* our channel, while bidirectional */
static volatile DmaCb    *s_cb[2];              /* the two chains */
static int                s_rx = 0;             /* the chain the next send starts */
static volatile uint32_t *s_regval  = NULL;
static volatile uint32_t *s_idle_dma = NULL;    /* one idle word the chain writes */
static volatile uint32_t *s_rxbuf[2];           /* reply samples, one buffer per chain */
static volatile uint32_t *s_turn_cs = NULL;     /* per chain: SMI_CS as the wait before the turn last read it */
static volatile uint32_t *s_stamp   = NULL;     /* system timer, timing reads at init */
static int                s_dma_reqw = 2;
static int                s_turn_reads = 0;     /* reads of SMI_CS in the wait before the turn */

#define CB_TURN          1          /* the chain's wait before the turn */
#define TURN_MARGIN_PS   1000000u   /* waited on top of the words still going out */
#define TURN_READS_MAX   4096
#define TIME_READS_N     2048
static uint32_t  s_tx_len_units = 0;            /* SMI_L for the frame and its pad */
static int       s_reply_len_units = 0;
static int       s_reply_words = 0;

/* One DShot bit as SMI samples: s_seg_h high, s_seg_d carrying the bit, the
 * rest low. */
static int s_seg_h, s_seg_d, s_seg_l;
/* Sample index -> FIFO word index and bit position inside that word. */
static int s_word_shift, s_word_mask;
static int s_shift[4];

static const uint32_t s_zero_words[MAX_WORDS];
static uint32_t       s_idle_words[MAX_WORDS];   /* the line at rest: low, or high when bidir */

static inline uint32_t s_rd(int off)             { return s_hw.smi[REG(off)]; }
static inline void     s_wr(int off, uint32_t v) { s_hw.smi[REG(off)] = v; }

static void s_pins_plain_low(void)
{
    if (!s_cfg.dry_run) smi_hw_pins_plain_low(&s_hw, s_gpios, s_count);
}

/* Pull-ups hold the line high while the SMI listens for a reply. The pulls
 * the pins had go back at teardown. */
static bool    s_pulled = false;
static uint8_t s_pull_was[DSHOT_MAX_MOTORS];

static void s_pins_pull_up(void)
{
    if (s_cfg.dry_run) return;
    smi_hw_pins_pull_up(&s_hw, s_gpios, s_count, s_pull_was);
    s_pulled = true;
}

static void s_pins_pull_back(void)
{
    if (!s_pulled) return;
    smi_hw_pins_pull(&s_hw, s_gpios, s_count, s_pull_was);
    s_pulled = false;
}

/* =========================================================================
 * Clock
 * ========================================================================= */
/* Pick the SMI clock divider and the cycle length in clocks that come closest
 * to want_ns. Slower clocks win ties, and cycles of fewer than 8 clocks are
 * only used when nothing longer fits. */
static int s_solve_timing(double want_ns, double pll_ns,
                          int *divi, int *clocks, double *got_ns)
{
    for (int pass = 0; pass < 2; pass++) {
        int    n_min = (pass == 0) ? 8 : 3;
        double best  = -1.0;
        for (int d = SMI_DIVI_MAX; d >= SMI_DIVI_MIN; d--) {
            double tc = d * pll_ns;
            int    n  = (int)(want_ns / tc + 0.5);
            if (n < n_min || n > SMI_CYCLE_MAX) continue;
            double err = n * tc - want_ns;
            if (err < 0) err = -err;
            if (best < 0 || err < best - 1e-6) {
                best    = err;
                *divi   = d;
                *clocks = n;
                *got_ns = n * tc;
            }
        }
        if (best >= 0) return 0;
    }
    return -1;
}

/* =========================================================================
 * Frame encoding
 * ========================================================================= */
static uint16_t s_dshot_frame(uint16_t value, bool telemetry)
{
    uint16_t packet = (uint16_t)(((value & 0x7FF) << 1) | (telemetry ? 1u : 0u));
    uint16_t crc    = (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F);
    if (s_cfg.bidir) crc ^= 0x0F;        /* inverted CRC asks for a reply */
    return (uint16_t)((packet << 4) | crc);
}

/* Every bit starts with s_seg_h samples that are the same for all frames
 * (high; low when inverted) and ends with s_seg_l that are too (low; high
 * when inverted). Only the s_seg_d samples in between carry the bit. Those
 * constant samples are laid out once in s_template, and s_dslot lists where
 * each bit's data samples go. */
#define SEG_D_MAX 3
static uint32_t s_template[MAX_WORDS];
static uint16_t s_dslot_word[DSHOT_BITS][SEG_D_MAX];
static uint8_t  s_dslot_shift[DSHOT_BITS][SEG_D_MAX];

static void s_build_template(void)
{
    memset(s_template, 0, sizeof(s_template));
    uint32_t head = s_cfg.bidir ? 0 : s_all_bits;
    uint32_t tail = s_cfg.bidir ? s_all_bits : 0;
    int si = 0;
    for (int bi = 0; bi < DSHOT_BITS; bi++) {               /* MSB first */
        for (int k = 0; k < s_seg_h; k++, si++)
            s_template[si >> s_word_shift] |= head << s_shift[si & s_word_mask];
        for (int k = 0; k < s_seg_d; k++, si++) {
            s_dslot_word[bi][k]  = (uint16_t)(si >> s_word_shift);
            s_dslot_shift[bi][k] = (uint8_t)s_shift[si & s_word_mask];
        }
        for (int k = 0; k < s_seg_l; k++, si++)
            s_template[si >> s_word_shift] |= tail << s_shift[si & s_word_mask];
    }
}

static void s_build_words(const uint16_t *frames, uint32_t *w)
{
    memcpy(w, s_template, sizeof(uint32_t) * (size_t)s_info.frame_words);

    for (int bi = 0; bi < DSHOT_BITS; bi++) {
        int b = DSHOT_BITS - 1 - bi;
        uint32_t ones = 0;
        for (int m = 0; m < s_count; m++)
            if ((frames[m] >> b) & 1u) ones |= s_pin_bit[m];
        /* Inverted DShot carries the bit upside down: high where it is 0. */
        uint32_t data = s_cfg.bidir ? (s_all_bits & ~ones) : ones;
        if (!data) continue;
        for (int k = 0; k < s_seg_d; k++)
            w[s_dslot_word[bi][k]] |= data << s_dslot_shift[bi][k];
    }
}

/* =========================================================================
 * Transfer
 * ========================================================================= */
static inline bool s_smi_busy(uint32_t cs)
{
    return (cs & SMI_CS_ACTIVE) || !(cs & SMI_CS_TXE);
}

/* Load one frame and start it. The SMI must be idle. */
static void s_load_and_start(const uint32_t *w)
{
    int n = s_info.frame_words;
    for (int i = 0; i < n; i++)
        s_wr(SMI_D, w[i]);
    s_wr(SMI_CS, s_cs_base | SMI_CS_START);
    s_last_start_ns = smi_hw_now_ns();
}

/* Program the transfer count. SMI_L is a setup register: written while the
 * block is enabled it raises SETERR, so the block is disabled around the
 * write, which also aborts a transfer in progress and empties the FIFO.
 * WRITE stays set throughout: dropping it turns the data pins around. */
static void s_set_len(int transfers)
{
    s_wr(SMI_CS, s_cs_base & ~SMI_CS_ENABLE);
    int64_t t0 = smi_hw_now_ns();
    for (;;) {
        int64_t t = smi_hw_now_ns();
        if (!(s_rd(SMI_CS) & (SMI_CS_ENABLE | SMI_CS_ACTIVE))) break;
        if (t - t0 > 100000LL) break;
    }
    s_wr(SMI_L, (uint32_t)transfers);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
}

/* Abort whatever the SMI is stuck in and leave the pins at rest. */
static void s_recover(void)
{
    s_set_len(s_info.len_units);
    /* The aborted frame may have stopped mid-bit. */
    s_load_and_start(s_idle_words);
}

/* =========================================================================
 * Bidirectional: one cycle
 *
 * dshot_send() itself puts the SMI in write mode with the length of the
 * frame and its idle pad, writes the frame (and the pad words but the last,
 * if there are more than the one by default) into the FIFO, starts the DMA
 * chain and then the SMI. The chain:
 *   1    the last pad word, paced by the SMI: the request only comes once
 *        the FIFO has drained below REQW words
 *   2    a wait while those words and the one the SMI is part way through
 *        go out: reads of SMI_CS, as many as REQW + 1 words take plus a
 *        margin, at the time a read took at init. The SMI then stops on its
 *        own, holding the line high.
 *   3-6  read mode: disable (the pins become inputs), reply length, enable
 *        and clear, START
 *   7    reply samples from the FIFO into memory, paced by the SMI
 *   8-12 back to write mode, one idle word out
 * Turned to read mode while still sending, the SMI now and then took every
 * pin low for 1-3 us there, and again when the chain turned it back to write
 * mode: in 0.2-0.4 % of cycles on a Pi 4, and four Bluejay ESCs on a Zero 2 W
 * all missed the same 0.2-0.3 % of replies. The wait keeps the SMI_CS it read
 * last: if the SMI was still sending then, the wait grows for the cycles
 * after (DshotInfo.early_turns).
 *
 * The chain used to load the frame as well. That put about 15 us between
 * dshot_send() and the frame on the Pi 4 and the Zero 2 W alike, a cycle's
 * worth of time that matters at DShot600 and 8 kHz; the CPU loads it in a
 * few microseconds.
 * ========================================================================= */
static inline uint32_t s_bus(const volatile void *p)
{
    return smi_hw_bus(&s_dmac, p);
}

static inline bool s_dma_active(void)
{
    return (s_dma_ch[REG(DMA_CS)] & DMA_CS_ACTIVE) != 0;
}

static void s_dma_reset(void)
{
    smi_hw_dma_reset(&s_dmac);
}

static void s_cb_set(int c, int i, uint32_t ti, uint32_t src, uint32_t dst, uint32_t len)
{
    volatile DmaCb *cb = &s_cb[c][i];
    cb->ti     = ti;
    cb->src    = src;
    cb->dst    = dst;
    cb->len    = len;
    cb->stride = 0;
    cb->next   = 0;
    cb->pad[0] = cb->pad[1] = 0;
    if (i > 0) s_cb[c][i - 1].next = s_bus(cb);
}

static uint32_t s_len_units(int samples)
{
    int bytes = (s_info.width == 8) ? 1 : (s_info.width == 16) ? 2 : 4;
    return (uint32_t)((s_info.len_units == s_info.frame_samples) ? samples : samples * bytes);
}

static void s_dma_build_chain(void)
{
    const uint32_t smi = BUS_PERIPH + OFS_SMI;
    const uint32_t reg = DMA_TI_WAIT_RESP | DMA_TI_NO_WIDE;
    int tx_words = s_info.frame_words + s_info.pad_words;

    s_tx_len_units         = s_len_units(tx_words * s_info.samples_per_word);
    s_regval[RV_W_DISABLE] = s_cs_base & ~SMI_CS_ENABLE;
    s_regval[RV_W_ENABLE]  = s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS;
    s_regval[RV_W_START]   = s_cs_base | SMI_CS_START;
    s_regval[RV_R_DISABLE] = s_cs_read & ~SMI_CS_ENABLE;
    s_regval[RV_R_LEN]     = (uint32_t)s_reply_len_units;
    s_regval[RV_R_ENABLE]  = s_cs_read | SMI_CS_CLEAR | SMI_CS_ERRORS;
    s_regval[RV_R_START]   = s_cs_read | SMI_CS_START;
    s_regval[RV_IDLE_LEN]  = s_len_units(s_info.samples_per_word);

    for (int c = 0; c < 2; c++) {
        int i = 0;
        s_cb_set(c, i++, reg | DMA_TI_DEST_DREQ | DMA_TI_PERMAP(DREQ_SMI),
                 s_bus(s_idle_dma), smi + SMI_D, 4);
        s_cb_set(c, i++, reg, smi + SMI_CS, s_bus(&s_turn_cs[c]), (uint32_t)s_turn_reads * 4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_R_DISABLE]), smi + SMI_CS, 4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_R_LEN]),     smi + SMI_L,  4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_R_ENABLE]),  smi + SMI_CS, 4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_R_START]),   smi + SMI_CS, 4);
        s_cb_set(c, i++, reg | DMA_TI_DEST_INC | DMA_TI_SRC_DREQ | DMA_TI_PERMAP(DREQ_SMI),
                 smi + SMI_D, s_bus(s_rxbuf[c]), (uint32_t)s_reply_words * 4);
        /* Back to write mode, and send one idle word. The pins go back to
         * the last sample the SMI sent, the pad's high, but a turn that cut
         * the SMI off could leave them low until the next frame (seen without
         * the idle word, 2026-11-30, Pi 4); the idle word ends that within
         * 1-3 us. */
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_W_DISABLE]), smi + SMI_CS, 4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_IDLE_LEN]),  smi + SMI_L,  4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_W_ENABLE]),  smi + SMI_CS, 4);
        s_cb_set(c, i++, reg, s_bus(s_idle_dma),              smi + SMI_D,  4);
        s_cb_set(c, i++, reg, s_bus(&s_regval[RV_W_START]),   smi + SMI_CS, 4);
    }
}

/* Write mode with the length of the frame and its pad, and the FIFO loaded
 * with all of it but the last pad word, which the chain adds once the FIFO
 * is down to REQW words. The SMI is idle here: the chain before has ended. */
static void s_dma_load(const uint32_t *w)
{
    s_set_len((int)s_tx_len_units);
    for (int i = 0; i < s_info.frame_words; i++)
        s_wr(SMI_D, w[i]);
    for (int i = 1; i < s_info.pad_words; i++)
        s_wr(SMI_D, s_idle_words[0]);
}

static void s_dma_start(void)
{
    smi_hw_dma_wmb();
    s_dma_ch[REG(DMA_CS)]        = DMA_CS_END;            /* clear the last END */
    s_dma_ch[REG(DMA_CONBLK_AD)] = s_bus(&s_cb[s_rx][0]);
    s_dma_ch[REG(DMA_CS)]        = DMA_CS_ACTIVE | DMA_CS_PRIO(8) |
                                   DMA_CS_PANIC(15) | DMA_CS_WAIT_WR;
}

/* What chain c's wait before the turn read last, once it has ended: if the
 * SMI was still sending, the turn cut it off. The next cycles wait longer. */
static void s_check_turn(int c)
{
    if (!(s_turn_cs[c] & SMI_CS_ACTIVE)) return;
    s_info.early_turns++;
    if (s_turn_reads >= TURN_READS_MAX) return;
    s_turn_reads += s_turn_reads / 4 + 1;
    if (s_turn_reads > TURN_READS_MAX) s_turn_reads = TURN_READS_MAX;
    s_cb[0][CB_TURN].len = (uint32_t)s_turn_reads * 4;
    s_cb[1][CB_TURN].len = (uint32_t)s_turn_reads * 4;
    s_info.turn_reads = s_turn_reads;
}

/* A cycle that has ended (cs as read after the end): whether its window can
 * be read. A chain that ended in a DMA error has samples that cannot be
 * trusted; the error is counted and cleared here, so that the next send
 * does not find it again. */
static bool s_dma_ended(uint32_t cs)
{
    s_reading = false;
    if (!(cs & DMA_CS_ERROR)) return true;
    s_info.dma_errors++;
    s_info.reply_dropped++;
    s_dma_reset();
    return false;
}

/* Copy out the window of chain c, which has ended. */
static void s_rx_read(int c, uint32_t *rx)
{
    smi_hw_dma_rmb();
    s_check_turn(c);
    /* Uncached memory: one wide copy is much cheaper than word reads. */
    memcpy(rx, (const void *)s_rxbuf[c], (size_t)s_reply_words * 4);
    s_info.collects++;
}

static int s_dma_send(const uint16_t *frames)
{
    uint32_t cs = s_dma_ch[REG(DMA_CS)];        /* one slow bus read for both checks */
    if (cs & DMA_CS_ACTIVE) {
        if (smi_hw_now_ns() - s_last_start_ns <= s_stall_ns + s_read_stall_ns) {
            s_info.busy_skips++;
            return -2;
        }
        /* Read again after the clock: a preemption since the read above
         * cannot make a chain that has since ended look stuck. */
        cs = s_dma_ch[REG(DMA_CS)];
    }
    if (cs & DMA_CS_ACTIVE) {
        /* A chain that never ends: stop it and start over. */
        s_info.stall_recover++;
        s_dma_reset();
        if (s_reading) s_info.reply_dropped++;
    } else if (s_reading && s_wanted) {
        /* A collect found this cycle still running, and it has ended since:
         * its window stays for the next collect, and this frame goes out on
         * the other chain. */
        if (s_dma_ended(cs)) {
            s_kept = s_rx;
            s_rx  ^= 1;
        }
    } else {
        if (cs & DMA_CS_ERROR) {
            s_info.dma_errors++;
            s_dma_reset();
        }
        if (s_reading) s_info.reply_dropped++;
    }
    s_wanted = false;

    uint32_t w[MAX_WORDS];
    s_build_words(frames, w);
    s_dma_load(w);

    /* The chain starts before the frame: it waits on the FIFO, so a delay
     * between the two can only hold the frame back, never leave it waiting
     * for its last pad word with the reply due. */
    s_dma_start();
    s_wr(SMI_CS, s_cs_base | SMI_CS_START);
    s_last_start_ns = smi_hw_now_ns();
    s_reading = true;
    s_info.sends++;
    return 0;
}

/* The chain's status, after waiting up to wait_ns for it to end. */
static uint32_t s_dma_wait(void)
{
    uint32_t cs = s_dma_ch[REG(DMA_CS)];
    if (!(cs & DMA_CS_ACTIVE) || s_cfg.wait_ns <= 0) return cs;

    int64_t t0 = smi_hw_now_ns();
    int64_t t  = t0;
    for (;;) {
        t  = smi_hw_now_ns();
        cs = s_dma_ch[REG(DMA_CS)];
        if (!(cs & DMA_CS_ACTIVE) || t - t0 > s_cfg.wait_ns) break;
    }
    s_info.waits++;
    if ((uint32_t)(t - t0) > s_info.wait_max_ns) s_info.wait_max_ns = (uint32_t)(t - t0);
    return cs;
}

/* Whether the last cycle's samples are ready: 1 ready (copied into rx),
 * 0 none to take (none since the last, or lost: a stall, a DMA error),
 * -2 still running. A window kept by a send comes first. */
static int s_dma_take(uint32_t *rx)
{
    if (s_kept >= 0) {
        s_rx_read(s_kept, rx);
        s_kept = -1;
        return 1;
    }
    if (!s_reading) return 0;
    uint32_t cs = s_dma_wait();
    if (cs & DMA_CS_ACTIVE) {
        if (smi_hw_now_ns() - s_last_start_ns <= s_stall_ns + s_read_stall_ns) {
            s_wanted = true;
            return -2;
        }
        cs = s_dma_ch[REG(DMA_CS)];             /* after the clock, as in s_dma_send */
    }
    if (cs & DMA_CS_ACTIVE) {
        s_info.stall_recover++;
        s_info.reply_dropped++;
        s_dma_reset();
        s_reading = false;
        return 0;
    }
    if (!s_dma_ended(cs)) return 0;
    s_rx_read(s_rx, rx);
    return 1;
}

static inline uint32_t s_sample_mask(void)
{
    return (s_info.width == 8) ? 0xFFu : (s_info.width == 16) ? 0xFFFFu : 0x3FFFFu;
}

static int s_dma_collect(uint8_t level[][DSHOT_REPLY_MAX])
{
    uint32_t rx[DSHOT_REPLY_MAX];
    int rc = s_dma_take(rx);
    if (rc <= 0) return rc;

    int spw = s_info.samples_per_word;
    uint32_t sample_mask = s_sample_mask();
    for (int i = 0; i < s_reply_words; i++) {
        uint32_t w = rx[i];
        for (int k = 0; k < spw; k++) {
            uint32_t smp = (w >> s_shift[k]) & sample_mask;
            int      idx = i * spw + k;
            for (int m = 0; m < s_count; m++)
                level[m][idx] = (smp & s_pin_bit[m]) ? 1 : 0;
        }
    }
    /* The first sample of a read comes out low whatever the pad: drop it. */
    for (int m = 0; m < s_count; m++)
        level[m][0] = level[m][1];
    return s_reply_words * spw;
}

/* The same window as level changes. At width 16 four samples are taken at
 * a time, as one 64-bit chunk: the chunk moved up by a sample, with the
 * last sample of the chunk before moved in under it, puts every sample next
 * to the one before it, so one XOR finds all changes in the chunk. Most
 * chunks have none and cost a few instructions; only the pins that changed
 * are visited. changed has a bit per pin and sample: bit 16 k + b is pin b
 * at sample idx + k. */
static inline void s_add_edges(DshotReplyEdges *e, uint64_t changed, int idx)
{
    do {
        int p = __builtin_ctzll(changed);
        int m = s_motor_of_bit[p & 15];
        changed &= changed - 1;
        if (e->n_edges[m] < DSHOT_REPLY_EDGES_MAX)
            e->edge[m][e->n_edges[m]++] = (uint16_t)(idx + (p >> 4));
        else
            e->overflow[m] = true;
    } while (changed);
}

/* Words i and i + 1: samples 2i to 2i + 3, the first in the low bits. */
static inline uint64_t s_chunk(const uint32_t *rx)
{
    return (uint64_t)rx[0] | ((uint64_t)rx[1] << 32);
}

/* 16-bit width, two samples per word (pins up to GPIO 23). The window has
 * at least 16 words (s_configure_reply). */
static int s_collect_edges_16(const uint32_t *rx, DshotReplyEdges *e)
{
    const uint64_t all   = s_all_bits;
    const uint64_t lanes = all | (all << 16) | (all << 32) | (all << 48);
    const int      n     = s_reply_words;
    const uint32_t first = rx[0] >> 16;        /* sample 1; sample 0 is not the line */
    for (int m = 0; m < s_count; m++)
        e->first_level[m] = (first & s_pin_bit[m]) ? 1 : 0;
    memset(e->n_edges, 0, sizeof(e->n_edges));
    memset(e->overflow, 0, sizeof(e->overflow));

    /* Samples 0-3: only 2 and 3 have a sample of the line before them. */
    uint64_t prev = s_chunk(rx);
    uint64_t d = (prev ^ (prev << 16)) & lanes & ~0xFFFFFFFFull;
    if (d) s_add_edges(e, d, 0);

    int i = 2;
    for (; i + 3 < n; i += 4) {                 /* eight samples a turn */
        uint64_t x0 = s_chunk(&rx[i]);
        uint64_t x1 = s_chunk(&rx[i + 2]);
        uint64_t d0 = x0 ^ ((x0 << 16) | (prev >> 48));
        uint64_t d1 = x1 ^ ((x1 << 16) | (x0 >> 48));
        prev = x1;
        if (((d0 | d1) & lanes) == 0) continue;
        if (d0 & lanes) s_add_edges(e, d0 & lanes, 2 * i);
        if (d1 & lanes) s_add_edges(e, d1 & lanes, 2 * i + 4);
    }
    for (; i + 1 < n; i += 2) {
        uint64_t x = s_chunk(&rx[i]);
        d = (x ^ ((x << 16) | (prev >> 48))) & lanes;
        prev = x;
        if (d) s_add_edges(e, d, 2 * i);
    }
    if (i < n) {                                /* an odd last word */
        uint64_t x = rx[i];
        d = (x ^ ((x << 16) | (prev >> 48))) & lanes & 0xFFFFFFFFull;
        if (d) s_add_edges(e, d, 2 * i);
    }
    e->n_samples = n * 2;
    return e->n_samples;
}

static int s_dma_collect_edges(DshotReplyEdges *e)
{
    uint32_t rx[DSHOT_REPLY_MAX];
    int rc = s_dma_take(rx);
    if (rc <= 0) return rc;
    if (s_info.width == 16) return s_collect_edges_16(rx, e);

    int      n    = s_reply_words * s_info.samples_per_word;
    uint32_t mask = s_sample_mask();

    /* sample 0 is not the line (see s_dma_collect): start at sample 1 */
    uint32_t prev = (rx[1 >> s_word_shift] >> s_shift[1 & s_word_mask]) & mask;
    for (int m = 0; m < s_count; m++) {
        e->first_level[m] = (prev & s_pin_bit[m]) ? 1 : 0;
        e->n_edges[m]     = 0;
        e->overflow[m]    = false;
    }
    /* Most words hold the same level in every sample: compare the whole word
     * against the last level copied into every lane and skip it. */
    int      spw = s_info.samples_per_word;
    uint32_t lanes = 0, steady = 0;
    for (int k = 0; k < spw; k++) lanes |= s_all_bits << s_shift[k];
    for (int k = 0; k < spw; k++) steady |= (prev & s_all_bits) << s_shift[k];

    for (int i = 0; i < s_reply_words; i++) {
        uint32_t w = rx[i];
        if (i > 0 && ((w ^ steady) & lanes) == 0) continue;
        for (int k = 0; k < spw; k++) {
            int idx = i * spw + k;
            if (idx < 2) continue;
            uint32_t smp  = (w >> s_shift[k]) & mask;
            uint32_t diff = (smp ^ prev) & s_all_bits;
            prev = smp;
            if (!diff) continue;
            for (int m = 0; m < s_count; m++) {
                if (!(diff & s_pin_bit[m])) continue;
                if (e->n_edges[m] < DSHOT_REPLY_EDGES_MAX)
                    e->edge[m][e->n_edges[m]++] = (uint16_t)idx;
                else
                    e->overflow[m] = true;
            }
        }
        steady = 0;
        for (int k = 0; k < spw; k++) steady |= (prev & s_all_bits) << s_shift[k];
    }
    e->n_samples = n;
    return n;
}

/* How long the DMA takes to read SMI_CS and store it, as the wait before
 * the turn does, on the system timer over TIME_READS_N reads. The shortest
 * of a few runs stands: other traffic on the bus only slows reads down,
 * which makes the wait longer, never shorter. */
static int s_dma_time_reads(void)
{
    const uint32_t reg = DMA_TI_WAIT_RESP | DMA_TI_NO_WIDE;
    const uint32_t clo = BUS_PERIPH + OFS_ST + ST_CLO;
    s_cb_set(0, 0, reg, clo, s_bus(&s_stamp[0]), 4);
    s_cb_set(0, 1, reg, BUS_PERIPH + OFS_SMI + SMI_CS, s_bus(&s_turn_cs[0]), TIME_READS_N * 4);
    s_cb_set(0, 2, reg, clo, s_bus(&s_stamp[1]), 4);

    uint32_t best_us = 0;
    for (int k = 0; k < 5; k++) {
        s_stamp[0] = s_stamp[1] = 0;
        s_dma_start();
        int64_t t0 = smi_hw_now_ns();
        while (s_dma_active() && smi_hw_now_ns() - t0 < 2000000LL)
            ;
        if (s_dma_active() || (s_dma_ch[REG(DMA_CS)] & DMA_CS_ERROR)) {
            s_dma_reset();
            continue;
        }
        smi_hw_dma_rmb();
        uint32_t us = s_stamp[1] - s_stamp[0];
        if (us > 0 && us < 1000000u && (best_us == 0 || us < best_us)) best_us = us;
    }
    if (best_us == 0) return -1;
    s_info.read_ps = (uint32_t)((uint64_t)best_us * 1000000u / TIME_READS_N);
    return 0;
}

/* Map the DMA registers and the uncached buffer, check the channel is idle,
 * and set the SMI to raise DMA requests. */
static int s_dma_setup(void)
{
    if (smi_hw_dma_open(&s_dmac, &s_hw, s_cfg.dma_channel, "dshot") < 0) return -1;
    s_dma_ch = s_dmac.ch;

    uint8_t *base = s_dmac.mine;
    s_cb[0]    = (volatile DmaCb *)base;                      /* 32-byte aligned, */
    s_cb[1]    = (volatile DmaCb *)(base + 0x200);            /* 12 blocks each */
    s_regval   = (volatile uint32_t *)(base + 0x400);
    s_idle_dma = (volatile uint32_t *)(base + 0x800);
    s_turn_cs  = (volatile uint32_t *)(base + 0x840);
    s_stamp    = (volatile uint32_t *)(base + 0x880);
    s_rxbuf[0] = (volatile uint32_t *)(base + 0x1000);
    s_rxbuf[1] = (volatile uint32_t *)(base + 0x2000);
    s_rx       = 0;

    *s_idle_dma = s_idle_words[0];

    if (s_dma_time_reads() < 0) {
        fprintf(stderr, "dshot: DMA channel %d did not run\n", s_dmac.channel);
        return -1;
    }
    /* Once the chain has added the last pad word, the FIFO holds REQW words
     * and the SMI has just begun one more: on a Pi 4 the SMI went on sending
     * for REQW + 1 words and at most 0.3 us longer, at REQW 1-4 and every
     * speed. */
    uint64_t word_ps = (uint64_t)s_info.samples_per_word * s_info.sample_ps;
    uint64_t need_ps = (uint64_t)(s_dma_reqw + 1) * word_ps + TURN_MARGIN_PS;
    s_turn_reads = (int)((need_ps + s_info.read_ps - 1) / s_info.read_ps);
    if (s_turn_reads > TURN_READS_MAX) s_turn_reads = TURN_READS_MAX;
    s_info.turn_reads = s_turn_reads;
    s_dma_build_chain();

    uint32_t dmc = SMI_DMC_DMAEN |
                   (1u << SMI_DMC_PANICR_SHIFT) | (1u << SMI_DMC_REQR_SHIFT) |
                   ((uint32_t)s_dma_reqw << SMI_DMC_PANICW_SHIFT) |
                   (uint32_t)s_dma_reqw;
    s_wr(SMI_CS, s_cs_base & ~SMI_CS_ENABLE);
    s_wr(SMI_DMC, dmc);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    s_info.dma_channel = s_dmac.channel;
    return 0;
}

/* Time a few cycles, from the send until the chain has ended, while the
 * pins are not yet the SMI's: nothing reaches the ESC. The shortest stands
 * for the cycle; the others were held up by whatever ran meanwhile. A turn
 * that came early makes the wait grow, and the timing starts over. */
static void s_dma_time_cycle(void)
{
    uint16_t frames[DSHOT_MAX_MOTORS];
    for (int m = 0; m < s_count; m++)
        frames[m] = s_dshot_frame(0, false);

    int64_t best = 0;
    for (int k = 0, timed = 0; k < 30 && timed < 5; k++) {
        int64_t t0 = smi_hw_now_ns();
        if (s_dma_send(frames) < 0) continue;
        int64_t t = t0;
        bool ended = false;
        while (!ended && t - t0 <= s_stall_ns + s_read_stall_ns) {
            t     = smi_hw_now_ns();
            ended = !s_dma_active();
        }
        s_reading = false;
        if (!ended) continue;
        /* Timed after the read that saw the end: the clock read before it
         * would let a preemption in between cut the run short, and the
         * shortest run stands. */
        t = smi_hw_now_ns();
        smi_hw_dma_rmb();
        uint32_t early = s_info.early_turns;
        s_check_turn(s_rx);
        if (s_info.early_turns != early) {
            best  = 0;
            timed = 0;
            continue;
        }
        timed++;
        if (best == 0 || t - t0 < best) best = t - t0;
    }
    s_info.cycle_ns = (uint32_t)best;
    s_info.sends    = 0;
}

static void s_dma_teardown(void)
{
    smi_hw_dma_close(&s_dmac);
    s_dma_ch = NULL;
    if (s_hw.smi) s_wr(SMI_DMC, 0);
}

bool dshot_busy(void)
{
    if (!s_initialized) return false;
    if (s_dma_ch) return s_dma_active();
    return s_smi_busy(s_rd(SMI_CS));
}

int dshot_send_raw(const uint16_t *frames)
{
    if (!s_initialized || !frames) return -1;
    if (s_dma_ch) return s_dma_send(frames);

    uint32_t cs = s_rd(SMI_CS);
    if (s_smi_busy(cs)) {
        s_info.busy_skips++;
        /* Busy long past a frame time means the SMI is stuck. The status is
         * read again after the clock, so that a preemption since the read
         * above cannot make a frame that has since finished look stuck. */
        if (smi_hw_now_ns() - s_last_start_ns > s_stall_ns && dshot_busy()) {
            s_info.stall_recover++;
            s_recover();
        }
        return -2;
    }
    if (cs & SMI_CS_ERRORS) {
        s_info.fifo_errors++;
        s_wr(SMI_CS, s_cs_base | (cs & SMI_CS_ERRORS));
    }

    uint32_t w[MAX_WORDS];
    s_build_words(frames, w);
    s_load_and_start(w);
    s_info.sends++;
    return 0;
}

int dshot_send_telem(const uint16_t *values, uint32_t telem_mask)
{
    if (!s_initialized || !values) return -1;

    uint16_t frames[DSHOT_MAX_MOTORS];
    for (int m = 0; m < s_count; m++)
        frames[m] = s_dshot_frame(values[m], (telem_mask >> m) & 1u);
    return dshot_send_raw(frames);
}

int dshot_send(const uint16_t *values)
{
    return dshot_send_telem(values, 0);
}

uint32_t dshot_read_pins(void)
{
    return s_hw.gpio ? s_hw.gpio[REG(GPLEV0)] : 0;
}

int dshot_bidir_collect(uint8_t level[][DSHOT_REPLY_MAX])
{
    if (!s_initialized || !s_dma_ch || !level) return -1;
    return s_dma_collect(level);
}

int dshot_bidir_collect_edges(DshotReplyEdges *edges)
{
    if (!s_initialized || !s_dma_ch || !edges) return -1;
    return s_dma_collect_edges(edges);
}

bool dshot_bidir_kept(void)
{
    return s_initialized && s_kept >= 0;
}

/* =========================================================================
 * Init-time checks
 * ========================================================================= */
static void s_dump_regs(const char *label)
{
    fprintf(stderr, "dshot: %s  CS=0x%08X L=%u DSW0=0x%08X FD=0x%08X "
            "CM_CTL=0x%08X CM_DIV=0x%08X\n", label,
            (unsigned)s_rd(SMI_CS), (unsigned)s_rd(SMI_L),
            (unsigned)s_rd(SMI_DSW0), (unsigned)s_rd(SMI_FD),
            (unsigned)s_hw.cm[REG(CM_SMICTL)], (unsigned)s_hw.cm[REG(CM_SMIDIV)]);
}

/* Measure the FIFO: how many words it takes before TXD drops, and how many
 * before it flags an overflow. It keeps taking a couple of words after TXD
 * drops; that headroom is there for DMA beats already under way. */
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
    if (cap == n + FIFO_OVERFILL_MAX) cap = n;     /* never overflowed: unknown */

    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (!(s_rd(SMI_CS) & SMI_CS_TXE)) {
        s_dump_regs("FIFO not empty after CLEAR");
        return -1;
    }
    s_info.fifo_words    = n;
    s_info.fifo_capacity = cap;
    return 0;
}

/* A frame loaded without START has to stay in the FIFO, or its first samples
 * reach the pins before the rest is there. Checked after a finished transfer,
 * which is the state every send starts from. */
static int s_check_hold(void)
{
    int n = (s_info.frame_words < s_info.fifo_words) ? s_info.frame_words
                                                     : s_info.fifo_words;
    for (int i = 0; i < n; i++)
        s_wr(SMI_D, 0);
    smi_hw_busy_wait_ns(2LL * s_info.frame_ns + 20000LL);

    uint32_t cs  = s_rd(SMI_CS);
    int      cnt = (int)(s_rd(SMI_FD) & SMI_FD_FCNT_MASK);
    bool     ok  = !(cs & SMI_CS_ACTIVE) && !(cs & SMI_CS_TXE) && cnt == n;
    if (!ok)
        s_dump_regs("FIFO drains before START");

    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    return ok ? 0 : -1;
}

enum { ST_OK = 0, ST_RETRY, ST_EARLY, ST_NO_START, ST_STUCK };

/* Send one all-low frame and time it from START to idle. */
static int s_selftest_once(uint32_t *ns)
{
    int64_t limit = 4LL * s_info.frame_ns + 1000000LL;
    bool    seen_active = false;

    s_load_and_start(s_zero_words);
    int64_t t0 = s_last_start_ns;

    for (;;) {
        int64_t  ta = smi_hw_now_ns() - t0;
        uint32_t cs = s_rd(SMI_CS);
        int64_t  tb = smi_hw_now_ns() - t0;

        if (cs & SMI_CS_ACTIVE) {
            seen_active = true;
        } else {
            if (cs & SMI_CS_TXE) {
                /* Finished. The time only counts if nothing got in between
                 * the two clock reads around the status. */
                if (tb - ta > SELFTEST_POLL_GAP_NS) return ST_RETRY;
                *ns = (uint32_t)tb;
                return ST_OK;
            }
            if (seen_active) return ST_EARLY;   /* stopped with data left */
        }
        if (ta > limit) {
            if (cs & SMI_CS_ACTIVE) return ST_STUCK;
            int left = (int)(s_rd(SMI_FD) & SMI_FD_FCNT_MASK);
            return (left != (s_info.frame_words & (int)SMI_FD_FCNT_MASK)) ? ST_EARLY
                                                                          : ST_NO_START;
        }
    }
}

/* Find the SMI_L value that makes one frame a complete transfer, and time
 * the frame. SMI_L counts transfers; a transfer that ends short is retried
 * with the byte count, which is what some user-space SMI code passes. */
static int s_selftest(void)
{
    int bytes_per_sample = (s_info.width == 8) ? 1 : (s_info.width == 16) ? 2 : 4;
    int candidates[2]    = { s_info.frame_samples,
                             s_info.frame_samples * bytes_per_sample };
    int n_cand = (candidates[0] == candidates[1]) ? 1 : 2;

    for (int c = 0; c < n_cand; c++) {
        s_info.len_units = candidates[c];
        s_set_len(s_info.len_units);

        uint32_t best = 0;
        int      good = 0, rc = ST_RETRY;
        for (int t = 0; t < SELFTEST_TRIES && good < SELFTEST_RUNS; t++) {
            uint32_t ns = 0;
            rc = s_selftest_once(&ns);
            if (rc == ST_RETRY) continue;
            if (rc != ST_OK) break;
            if (best == 0 || ns < best) best = ns;
            good++;
        }

        if (good > 0 && (rc == ST_OK || rc == ST_RETRY)) {
            if (s_rd(SMI_CS) & SMI_CS_ERRORS) {
                s_dump_regs("self-test frame raised a FIFO/settings error");
                return -1;
            }
            s_info.selftest_ns = best;
            return 0;
        }
        if (rc == ST_EARLY && c + 1 < n_cand)
            continue;

        s_dump_regs(rc == ST_EARLY    ? "self-test frame ended with data left in the FIFO" :
                    rc == ST_NO_START ? "self-test frame never started" :
                    rc == ST_STUCK    ? "self-test frame never finished" :
                                        "self-test frame could not be timed");
        return -1;
    }
    return -1;
}

/* Program clock, timing and FIFO mode for this many samples per bit and
 * measure the FIFO. Returns 0, 1 when a frame does not fit the FIFO, -1.
 *
 * Bluejay reads a 0 only while its high time lies between its threshold
 * (DShot_Pwm_Thr) and twice that: at DShot600 about 333-625 ns, or 20-37.5 %
 * of the bit. The 37.5 % of the DShot write-ups sits on the upper edge and
 * 25 % close to the lower one, so a slow edge or noise from a running motor
 * pushes either out. 7 samples per bit put a 0 at 2/7 (28.6 %), the middle
 * of that window, and a 1 at 5/7 (71.4 %), close to what Betaflight sends. */
static int s_configure(int spb)
{
    switch (spb) {
        case 7: s_seg_h = 2; s_seg_d = 3; break;
        case 4: s_seg_h = 1; s_seg_d = 2; break;
        default: s_seg_h = 1; s_seg_d = 1; break;
    }
    s_seg_l = spb - s_seg_h - s_seg_d;

    s_info.samples_per_bit = spb;
    s_info.frame_samples   = DSHOT_BITS * spb;
    s_info.frame_words     = s_info.frame_samples / s_info.samples_per_word;

    double pll_ns = 1e9 / (double)s_info.plld_hz;
    double bit_ns = 1e6 / (double)s_cfg.kbit;
    double got_ns = 0.0;
    int    clocks = 0;
    if (s_solve_timing(bit_ns / spb, pll_ns, &s_info.clk_divi, &clocks, &got_ns) < 0) {
        fprintf(stderr, "dshot: no SMI timing for %.1f ns per sample "
                "(PLLD %u Hz)\n", bit_ns / spb, (unsigned)s_info.plld_hz);
        return -1;
    }
    s_info.setup  = clocks / 4;
    if (s_info.setup < 1) s_info.setup = 1;
    s_info.hold   = s_info.setup;
    s_info.strobe = clocks - s_info.setup - s_info.hold;
    s_info.sample_ps = (uint32_t)(got_ns * 1000.0 + 0.5);
    s_info.bit_ns    = (uint32_t)(got_ns * spb + 0.5);
    s_info.t0h_ns    = (uint32_t)(got_ns * s_seg_h + 0.5);
    s_info.t1h_ns    = (uint32_t)(got_ns * (s_seg_h + s_seg_d) + 0.5);
    s_info.frame_ns  = (uint32_t)(got_ns * s_info.frame_samples + 0.5);
    s_stall_ns       = 4LL * s_info.frame_ns + 100000LL;

    s_wr(SMI_CS, 0);
    s_wr(SMI_DCS, 0);
    s_wr(SMI_DMC, 0);
    if (smi_hw_clock_start(&s_hw, s_info.clk_divi, "dshot") < 0) return -1;

    uint32_t ds = (s_width_code << SMI_DS_WIDTH_SHIFT) |
                  ((uint32_t)s_info.setup << SMI_DS_SETUP_SHIFT) |
                  ((uint32_t)s_info.hold  << SMI_DS_HOLD_SHIFT) |
                  (uint32_t)s_info.strobe;
    s_wr(SMI_A, 0);
    s_wr(SMI_DSR0, ds);
    s_wr(SMI_DSW0, ds);
    s_wr(SMI_L, (uint32_t)s_info.frame_samples);

    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (s_rd(SMI_CS) & SMI_CS_SETERR) {
        s_dump_regs("settings were not accepted (SETERR)");
        return -1;
    }

    if (s_probe_fifo() < 0) return -1;
    return (s_info.frame_words > s_info.fifo_capacity) ? 1 : 0;
}

/* The reply window of each speed (the table in dshot.h). */
static const struct { int kbit, window_ns, samples; } s_reply_windows[] = {
    {  150, 170000, 128 },
    {  300, 105000, 160 },
    {  600,  64000, 192 },
    { 1200,  52000, 256 },
};

/* Read timing for the reply window, on the clock the frames already use.
 * The DMA chain drains the FIFO as it fills, so the window is not limited by
 * the FIFO depth. */
static int s_configure_reply(void)
{
    double tc  = (double)s_info.clk_divi * 1e9 / (double)s_info.plld_hz;
    int    spw = s_info.samples_per_word;
    int    window_ns = 0, samples = 0;
    for (size_t i = 0; i < sizeof(s_reply_windows) / sizeof(s_reply_windows[0]); i++) {
        if (s_reply_windows[i].kbit == s_cfg.kbit) {
            window_ns = s_reply_windows[i].window_ns;
            samples   = s_reply_windows[i].samples;
        }
    }
    /* Every sample is read back out of uncached memory, which is most of
     * the CPU time a cycle costs, so the window gets no more samples than
     * the decoder needs. The environment can override both while tuning. */
    const char *e;
    if ((e = getenv("DSHOT_REPLY_WINDOW_NS"))) window_ns = atoi(e);
    if ((e = getenv("DSHOT_REPLY_SAMPLES")))   samples   = atoi(e);
    if (window_ns < 10000) {
        fprintf(stderr, "dshot: reply window %d ns is too short\n", window_ns);
        return -1;
    }
    if (samples < 32) samples = 32;
    if (samples > DSHOT_REPLY_MAX) samples = DSHOT_REPLY_MAX;
    samples -= samples % spw;

    double want = (s_cfg.reply_sample_ns > 0) ? (double)s_cfg.reply_sample_ns
                                              : (double)window_ns / samples;
    int n = (s_cfg.reply_sample_ns > 0) ? (int)(want / tc + 0.5) : (int)(want / tc + 0.999);
    if (n < 3) n = 3;
    if (n > SMI_CYCLE_MAX) n = SMI_CYCLE_MAX;

    int setup = n / 4;
    if (setup < 1) setup = 1;
    if (setup > 63) setup = 63;
    int strobe = n - 2 * setup;
    if (strobe > 127) strobe = 127;
    int hold = n - setup - strobe;
    if (hold > 63) hold = 63;
    if (strobe < 1) return -1;

    s_info.reply_samples   = samples;
    s_info.reply_setup     = setup;
    s_info.reply_strobe    = strobe;
    s_info.reply_hold      = hold;
    s_info.reply_sample_ps = (uint32_t)((setup + strobe + hold) * tc * 1000.0 + 0.5);
    s_reply_words     = samples / spw;
    s_reply_len_units = (s_info.len_units == s_info.frame_samples)
                      ? samples
                      : samples * ((s_info.width == 8) ? 1 : (s_info.width == 16) ? 2 : 4);
    s_read_stall_ns   = 4LL * samples * (int64_t)(s_info.reply_sample_ps / 1000) + 100000LL;

    uint32_t ds = (s_width_code << SMI_DS_WIDTH_SHIFT) |
                  ((uint32_t)setup << SMI_DS_SETUP_SHIFT) |
                  ((uint32_t)hold  << SMI_DS_HOLD_SHIFT) |
                  (uint32_t)strobe;
    s_wr(SMI_CS, s_cs_base & ~SMI_CS_ENABLE);
    s_wr(SMI_DSR0, ds);
    s_wr(SMI_CS, s_cs_base | SMI_CS_CLEAR | SMI_CS_ERRORS);
    if (s_rd(SMI_CS) & SMI_CS_SETERR) {
        s_dump_regs("reply read settings were not accepted (SETERR)");
        return -1;
    }
    return 0;
}

static void s_teardown(void)
{
    s_dma_teardown();
    if (s_hw.smi) {
        s_wr(SMI_DMC, 0);
        s_wr(SMI_CS, 0);
    }
    if (s_hw.cm)
        smi_hw_clock_stop(&s_hw);
    s_pins_pull_back();
    smi_hw_close(&s_hw);
}

static int s_fail(void)
{
    s_teardown();
    return -1;
}

/* =========================================================================
 * Public init / exit
 * ========================================================================= */
int dshot_init(const int *gpios, int count, const DshotConfig *cfg)
{
    if (s_initialized) {
        fprintf(stderr, "dshot_init: already initialised: dshot_exit() first\n");
        return -1;
    }
    if (!gpios || !cfg || count < 1 || count > DSHOT_MAX_MOTORS) {
        fprintf(stderr, "dshot_init: motor count 1-%d, got %d\n",
                DSHOT_MAX_MOTORS, count);
        return -1;
    }

    s_cfg = *cfg;
#ifdef NO_DRIVE
    s_cfg.dry_run = true;
#endif
    memset(&s_info, 0, sizeof(s_info));

    if (s_cfg.kbit != 150 && s_cfg.kbit != 300 &&
        s_cfg.kbit != 600 && s_cfg.kbit != 1200) {
        fprintf(stderr, "dshot_init: speed must be 150/300/600/1200, got %d\n",
                s_cfg.kbit);
        return -1;
    }
    if (s_cfg.samples_per_bit != 0 && s_cfg.samples_per_bit != 7 &&
        s_cfg.samples_per_bit != 4 && s_cfg.samples_per_bit != 3) {
        fprintf(stderr, "dshot_init: samples per bit must be 0, 7, 4 or 3, "
                "got %d\n", s_cfg.samples_per_bit);
        return -1;
    }

    int gpio_max = 0;
    s_count     = count;
    s_all_bits  = 0;
    s_gpio_mask = 0;
    memset(s_motor_of_bit, -1, sizeof(s_motor_of_bit));
    for (int i = 0; i < count; i++) {
        int g = gpios[i];
        if (g < DSHOT_GPIO_MIN || g > DSHOT_GPIO_MAX) {
            fprintf(stderr, "dshot_init: GPIO %d is not an SMI data pin "
                    "(GPIO %d-%d)\n", g, DSHOT_GPIO_MIN, DSHOT_GPIO_MAX);
            return -1;
        }
        if (s_gpio_mask & (1u << g)) {
            fprintf(stderr, "dshot_init: GPIO %d given twice\n", g);
            return -1;
        }
        s_gpios[i]   = g;
        s_pin_bit[i] = 1u << (g - DSHOT_GPIO_MIN);
        s_all_bits  |= s_pin_bit[i];
        s_motor_of_bit[g - DSHOT_GPIO_MIN] = (int8_t)i;
        s_gpio_mask |= 1u << g;
        if (g > gpio_max) gpio_max = g;
    }

    /* Sample order inside a FIFO word. 16 bit: low half first. 8 bit: bytes
     * 1, 0, 3, 2. 18 bit is not packed. */
    if (gpio_max <= DSHOT_GPIO_MIN + 7) {
        s_info.width = 8;
        s_width_code = SMI_WIDTH_CODE_8;
        s_info.samples_per_word = 4;
        s_shift[0] = 8; s_shift[1] = 0; s_shift[2] = 24; s_shift[3] = 16;
    } else if (gpio_max <= DSHOT_GPIO_MIN + 15) {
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
    s_word_mask  = s_info.samples_per_word - 1;
    s_word_shift = (s_info.samples_per_word == 4) ? 2 :
                   (s_info.samples_per_word == 2) ? 1 : 0;
    s_cs_base = SMI_CS_ENABLE | SMI_CS_WRITE |
                (s_info.samples_per_word > 1 ? SMI_CS_PXLDAT : 0);
    s_cs_read = s_cs_base & ~SMI_CS_WRITE;
    s_reading = s_wanted = false;
    s_kept    = -1;

    if (smi_hw_open(&s_hw, s_cfg.dry_run ? 0 : s_gpio_mask, "dshot_init") < 0) return -1;
    s_info.periph_base = s_hw.periph_base;
    s_info.plld_hz     = s_hw.plld_hz;

    /* The pins idle low as plain outputs until the SMI is known to work. */
    s_pins_plain_low();

    static const int all_spb[3] = { 7, 3, 4 };
    int rc = 1;
    for (int i = 0; i < 3 && rc == 1; i++) {
        if (s_cfg.samples_per_bit != 0 && s_cfg.samples_per_bit != all_spb[i])
            continue;
        rc = s_configure(all_spb[i]);
    }
    if (rc < 0) return s_fail();
    if (rc == 1) {
        fprintf(stderr, "dshot_init: a frame is %d FIFO words but the FIFO "
                "holds %d. Use fewer samples per bit, or pins on lower GPIOs "
                "(a narrower width packs more samples per word).\n",
                s_info.frame_words, s_info.fifo_capacity);
        return s_fail();
    }
    s_build_template();

    if (s_selftest() < 0) return s_fail();
    if (s_check_hold() < 0) return s_fail();

    uint32_t tol = s_info.frame_ns / 10 + 3000;
    if (s_info.selftest_ns + tol < s_info.frame_ns ||
        s_info.selftest_ns > s_info.frame_ns + tol) {
        fprintf(stderr, "dshot: ! self-test frame took %u ns, expected %u ns "
                "- the SMI clock is not what was assumed (PLLD %u Hz)\n",
                (unsigned)s_info.selftest_ns, (unsigned)s_info.frame_ns,
                (unsigned)s_info.plld_hz);
    }

    memset(s_idle_words, 0, sizeof(s_idle_words));
    if (s_cfg.bidir) {
        if (s_configure_reply() < 0) return s_fail();
        for (int si = 0; si < s_info.frame_samples; si++)
            s_idle_words[si >> s_word_shift] |= s_all_bits << s_shift[si & s_word_mask];
        s_pins_pull_up();
        /* Leave a high sample on the data lines before they become SMI
         * outputs: an inverted line rests high. */
        s_load_and_start(s_idle_words);
        int64_t t0 = smi_hw_now_ns();
        while (s_smi_busy(s_rd(SMI_CS)) && smi_hw_now_ns() - t0 < s_stall_ns)
            ;

        {
            /* The chain waits for the pad and the words still in the FIFO
             * to go out before it turns the pins around, so more pad words
             * or a higher write request threshold only put the turn later.
             * The environment can override them while tuning. */
            const char *e;
            s_info.pad_words = 1;
            if ((e = getenv("DSHOT_DMA_PAD")))  s_info.pad_words = atoi(e);
            if ((e = getenv("DSHOT_DMA_REQW"))) s_dma_reqw = atoi(e);
            if (s_info.pad_words < 1 ||
                s_info.frame_words + s_info.pad_words - 1 > s_info.fifo_words ||
                s_dma_reqw < 1 || s_dma_reqw > 63) {
                fprintf(stderr, "dshot: pad %d / REQW %d do not fit the FIFO\n",
                        s_info.pad_words, s_dma_reqw);
                return s_fail();
            }
            if (s_dma_setup() < 0) return s_fail();
        }
        s_dma_time_cycle();
        if (s_info.cycle_ns == 0) {
            fprintf(stderr, "dshot: the DMA cycle never ended, or the SMI was still "
                    "sending at every turn (%u early turns)\n", (unsigned)s_info.early_turns);
            return s_fail();
        }
    }

    /* The self-test left an all-low sample on the data lines (all-high when
     * bidirectional). */
    if (!s_cfg.dry_run) {
        for (int i = 0; i < s_count; i++)
            smi_hw_gpio_fsel(&s_hw, s_gpios[i], GPIO_FSEL_ALT1);
    }

    s_initialized = true;

    printf("dshot: init OK  DShot%d  %d samples/bit  width %d (%d/word)\n"
           "  sample %u.%03u ns  bit %u ns (T0H %u, T1H %u)  frame %u ns  "
           "(PLLD %u MHz / %d, setup %d strobe %d hold %d)\n"
           "  FIFO %d words (TXD drops at %d), frame %d words, SMI_L %d, "
           "self-test frame %u ns\n",
           s_cfg.kbit, s_info.samples_per_bit,
           s_info.width, s_info.samples_per_word,
           (unsigned)(s_info.sample_ps / 1000), (unsigned)(s_info.sample_ps % 1000),
           (unsigned)s_info.bit_ns, (unsigned)s_info.t0h_ns, (unsigned)s_info.t1h_ns,
           (unsigned)s_info.frame_ns,
           (unsigned)(s_info.plld_hz / 1000000u), s_info.clk_divi,
           s_info.setup, s_info.strobe, s_info.hold,
           s_info.fifo_capacity, s_info.fifo_words, s_info.frame_words,
           s_info.len_units, (unsigned)s_info.selftest_ns);
    if (s_cfg.bidir) {
        printf("  bidirectional: inverted frames, reply window %d samples x "
               "%u.%03u ns = %u us (setup %d strobe %d hold %d)\n",
               s_info.reply_samples,
               (unsigned)(s_info.reply_sample_ps / 1000), (unsigned)(s_info.reply_sample_ps % 1000),
               (unsigned)((uint64_t)s_info.reply_samples * s_info.reply_sample_ps / 1000000u),
               s_info.reply_setup, s_info.reply_strobe, s_info.reply_hold);
        uint64_t turn_ns = (uint64_t)s_info.turn_reads * s_info.read_ps / 1000u;
        printf("  DMA channel %d runs the cycle: %d pad word%s, REQW %d, "
               "turn after %d reads of %u ns (%u.%u us), send to end %u.%u us\n",
               s_info.dma_channel, s_info.pad_words, (s_info.pad_words == 1) ? "" : "s",
               s_dma_reqw, s_info.turn_reads, (unsigned)((s_info.read_ps + 500u) / 1000u),
               (unsigned)(turn_ns / 1000u), (unsigned)(turn_ns % 1000u / 100u),
               (unsigned)(s_info.cycle_ns / 1000u), (unsigned)(s_info.cycle_ns % 1000u / 100u));
    }
    if (s_cfg.dry_run) {
        printf("  dry run: pins not switched, nothing reaches the header\n");
    } else {
        printf("  pins:");
        for (int i = 0; i < s_count; i++)
            printf(" GPIO%d=SD%d", s_gpios[i], s_gpios[i] - DSHOT_GPIO_MIN);
        printf("\n");
    }
    return 0;
}

void dshot_exit(void)
{
    if (!s_initialized) return;

    int64_t t0 = smi_hw_now_ns();
    while (dshot_busy() && smi_hw_now_ns() - t0 < 2000000LL)
        ;

    s_pins_plain_low();
    s_teardown();

    s_initialized = false;
    s_count = 0;
}

void dshot_get_info(DshotInfo *info)
{
    if (info) *info = s_info;
}

void dshot_dump(void)
{
    if (!s_hw.smi) {
        printf("dshot_dump: not initialized\n");
        return;
    }
    uint32_t cs = s_rd(SMI_CS);
    uint32_t fd = s_rd(SMI_FD);

    printf("---- dshot dump ----\n");
    printf("SMI_CS=0x%08X  enable=%d write=%d pxldat=%d active=%d done=%d "
           "txe=%d txd=%d aferr=%d seterr=%d\n",
           (unsigned)cs, !!(cs & SMI_CS_ENABLE), !!(cs & SMI_CS_WRITE),
           !!(cs & SMI_CS_PXLDAT), !!(cs & SMI_CS_ACTIVE), !!(cs & SMI_CS_DONE),
           !!(cs & SMI_CS_TXE), !!(cs & SMI_CS_TXD),
           !!(cs & SMI_CS_AFERR), !!(cs & SMI_CS_SETERR));
    printf("SMI_L=%u  SMI_DSW0=0x%08X  SMI_FD=0x%08X (count=%u)\n",
           (unsigned)s_rd(SMI_L), (unsigned)s_rd(SMI_DSW0), (unsigned)fd,
           (unsigned)(fd & SMI_FD_FCNT_MASK));
    printf("CM_SMICTL=0x%08X(BUSY=%d)  CM_SMIDIV=0x%08X(DIVI=%u)\n",
           (unsigned)s_hw.cm[REG(CM_SMICTL)], !!(s_hw.cm[REG(CM_SMICTL)] & CM_BUSY),
           (unsigned)s_hw.cm[REG(CM_SMIDIV)],
           (unsigned)((s_hw.cm[REG(CM_SMIDIV)] >> 12) & 0xFu));
    printf("sends=%u busy_skips=%u fifo_errors=%u stall_recover=%u early_turns=%u\n",
           (unsigned)s_info.sends, (unsigned)s_info.busy_skips,
           (unsigned)s_info.fifo_errors, (unsigned)s_info.stall_recover,
           (unsigned)s_info.early_turns);
    printf("------------------------\n");
}
