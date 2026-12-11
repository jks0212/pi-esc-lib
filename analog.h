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

#ifndef ANALOG_H
#define ANALOG_H

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * analog — PWM-style ESC pulses out of the Secondary Memory Interface
 * =========================================================================
 * One frame per send: every pin goes high at the same instant and each falls
 * after its own width, on a grid of SMI samples (AnalogConfig.sample_ns).
 * Frames start at least AnalogConfig.period_ns apart.
 * PWM, OneShot125, OneShot42 and MultiShot differ only in their widths and
 * step (esc.h).
 *
 * A frame is far longer than the SMI FIFO (64 words), so a DMA channel feeds
 * it while it goes out. The CPU puts its first words into the FIFO, then the
 * chain writes START and the rest: one control block per stretch of identical
 * FIFO words, read with 128-bit reads from a fixed 16-byte block, paced by the
 * SMI's DMA request. Should the DMA fall behind, the SMI waits with the pins
 * where they are, so a pulse can only come out longer, and nothing flags it.
 * Kept to 12.5 M FIFO words a second, that did not happen with two cores
 * writing memory flat out (README).
 *
 * Needs root, the dma-buffer kernel module of pi-dma-buffer
 * (/dev/dma_buffer) and one legacy DMA channel that nothing else drives
 * (smi_hw.h), like bidirectional DShot.
 *
 * ! BCM2835/2836/2837/2711 only; the Raspberry Pi 5 has no SMI.
 * ! Only the pins passed to init become SMI outputs. SPI0 sits on GPIO 7-11.
 * ========================================================================= */

#define ANALOG_MAX_MOTORS  8

typedef struct {
    /* One SMI sample: the step of every width. Init takes the nearest the
     * SMI clock makes, but no shorter than 80 ns per FIFO word (20 ns at
     * width 8, 40 at 16, 80 at 18) unless allow_fast. */
    double   sample_ns;
    bool     allow_fast;
    /* The longest width a send may ask for. */
    uint32_t max_width_ns;
    /* The shortest time from one frame's start to the next: a send sooner
     * is skipped, whatever its widths. 0 = max_width_ns, so frames never
     * come quicker than the longest pulse allows. */
    uint32_t period_ns;
    /* Leave the pins alone. The SMI and the DMA run the same, but nothing
     * reaches the header. Always on when built with NO_DRIVE, for a board
     * whose SMI pins drive motors. */
    bool     dry_run;
    /* Legacy DMA channel 1-14 (1-10 on a BCM2711); 0 = ESC_DMA_CHANNEL.
     * Init refuses a channel that is already running. */
    int      dma_channel;
} AnalogConfig;

typedef struct {
    /* fixed at init */
    int      width;             /* 8, 16 or 18: narrowest reaching every pin */
    int      samples_per_word;
    int      clk_divi, setup, strobe, hold;
    uint32_t periph_base;
    uint32_t plld_hz;
    uint32_t sample_ps;         /* one SMI sample as programmed: the step */
    uint32_t max_samples;       /* max_width_ns in samples */
    uint32_t frame_max_ns;      /* the longest frame: max width and the low words after it */
    uint32_t period_ns;         /* the shortest from one frame's start to the next */
    int      fifo_words;        /* words the FIFO takes before TXD drops */
    int      fifo_capacity;     /* words it takes before it flags an overflow */
    int      prefill_words;     /* words the CPU puts in before the chain starts */
    int      reqw;              /* the chain is asked for words below this many in the FIFO */
    int      dma_channel;
    bool     dma_lite;
    int32_t  overhead_ns;       /* SMI ACTIVE beyond samples x sample time */
    int32_t  selftest_ns;       /* DMA-fed self-test frame beyond its expected time */
    /* running counters */
    uint32_t sends;
    uint32_t busy_skips;        /* send found the previous frame going out or in its period */
    uint32_t dma_errors;        /* DMA channel flagged an error */
    uint32_t fifo_errors;       /* SMI flagged a FIFO or settings error */
    uint32_t stall_recover;     /* a frame that never ended was aborted */
    int      cbs_max;           /* most control blocks a frame took */
} AnalogInfo;

/*
 * Map the registers, set up the SMI clock and timing, measure the FIFO, time
 * the SMI's own overhead, send a DMA-fed self-test frame, then switch the pins
 * to the SMI function (unless dry_run). gpios[] are GPIO 8-25, count
 * 1-ANALOG_MAX_MOTORS. Returns 0 / -1 with the reason on stderr, also while
 * initialised already (analog_exit() first). Until every check has passed
 * the pins are plain outputs driven low.
 */
int  analog_init(const int *gpios, int count, const AnalogConfig *cfg);

/* Wait for the frame in flight, return the pins to plain outputs driven low,
 * then stop the DMA, the SMI and its clock. */
void analog_exit(void);

/*
 * Send one frame. width_ns[] in the init gpios[] order, each 0 (no pulse) to
 * max_width_ns, rounded to the nearest sample. No syscalls. Returns
 *    0  frame started
 *   -1  not initialised / bad argument
 *   -2  the previous frame is still going out, or started less than
 *       period_ns ago; nothing was sent
 */
int  analog_send(const uint32_t *width_ns);

/* Whether a send now would return -2. Register and counter reads, no
 * syscalls. */
bool analog_busy(void);

/* Level of GPIO 0-31 as the pads see it, whatever function drives them. */
uint32_t analog_read_pins(void);

void analog_get_info(AnalogInfo *info);

/* Print the live SMI, clock and DMA registers and the counters. */
void analog_dump(void);

/* Bench check that needs no pins: the frame just sent, timed on the SMI's
 * ACTIVE flag by polling it until the frame has ended, so it keeps the CPU
 * busy for a frame. A FIFO the DMA lets run dry only ever lengthens a frame,
 * and only while some pulse is high (the frame ends right after the longest),
 * so ACTIVE beyond samples x sample time and the SMI's own overhead bounds how
 * much any pulse in it grew. */
typedef struct {
    double   active_ns;     /* ACTIVE, rise to fall */
    double   unc_ns;        /* rise and fall are each dated to a span: +- this */
    double   stretch_ns;    /* active_ns - samples x sample time - overhead_ns */
    uint32_t samples;
} AnalogFrameTime;

/* Call right after a send that returned 0. Returns 0 timed, 1 not timed (a
 * pause in the polling left the dates looser than 1 us, or the read that saw
 * the end was odd), -1 the frame did not end, the chain flagged an error or
 * a word was left over. */
int analog_time_frame(AnalogFrameTime *t);

#endif /* ANALOG_H */
