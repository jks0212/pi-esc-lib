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

#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * dshot — DShot frames out of the Secondary Memory Interface
 * =========================================================================
 * Two modes, chosen at init (DshotConfig.bidir):
 *
 *   DShot (default)   Self-contained: it maps the GPIO, SMI and clock-manager
 *                     registers through /dev/mem itself and needs no kernel
 *                     driver, DMA channel or other library.
 *   Bidirectional     The ESC answers every frame on the same wire with its
 *                     eRPM (dshot_telem.h). Needs, on top of the above:
 *                       - the dma-buffer kernel module of pi-dma-buffer
 *                         (/dev/dma_buffer, 1 MB of uncached memory); this
 *                         library takes its last ESC_DMA_BUF_BYTES (smi_hw.h),
 *                         pi-lib keeps to the rest;
 *                       - one legacy DMA channel (ESC_DMA_CHANNEL, 10, unless
 *                         set) that neither the kernel nor another library
 *                         drives;
 *                       - dshot_telem.c to decode the replies.
 *
 * Root is required in both.
 *
 * The SMI block clocks parallel words out on SD0-SD17 (GPIO 8-25) with a
 * cycle time its own clock sets in nanosecond steps. A DShot bit is drawn as
 * 7, 3 or 4 SMI samples. The CPU writes a whole frame into the SMI FIFO and
 * only then starts the transfer, so once a frame is on the wire nothing has
 * to keep up with it and nothing on the bus can stretch a sample.
 *
 * One frame goes out per send and nothing repeats on its own. The caller
 * sends at its control rate; an ESC that stops seeing frames stops the motor.
 *
 * The frame has to fit the SMI FIFO (64 words). Narrower SMI widths pack more
 * samples into a FIFO word, so the pins decide what is available:
 *     GPIO 8-15 (width  8): 7, 3 or 4 samples per bit
 *     GPIO 8-23 (width 16): 7, 3 or 4 samples per bit
 *     GPIO 8-25 (width 18): 3 or 4 samples per bit
 *
 * ! BCM2835/2836/2837/2711 only; the Raspberry Pi 5 has no SMI.
 * ! Only the pins passed to init become SMI outputs. SPI0 sits on GPIO 7-11.
 * ========================================================================= */

#define DSHOT_MAX_MOTORS  8
#define DSHOT_GPIO_MIN    8      /* SD0  */
#define DSHOT_GPIO_MAX    25     /* SD17 */

typedef struct {
    int  kbit;              /* 150 / 300 / 600 / 1200 */
    /* SMI samples per DShot bit. 0 picks the first that fits the FIFO, in
     * this order:
     *   7: T0H 2/7 (28.6 %), T1H 5/7 (71.4 %)
     *   3: T0H 1/3 (33.3 %), T1H 2/3 (66.7 %)
     *   4: T0H 1/4 (25 %),   T1H 3/4 (75 %)
     * Bluejay reads a 0 only for a high time of 20-37.5 % of the bit (about
     * 333-625 ns at DShot600); 7 samples put a 0 in the middle of that. */
    int  samples_per_bit;
    /* Leave the pins alone. The SMI is set up, tested and run exactly the
     * same, but nothing reaches the header. Always on when built with
     * NO_DRIVE, for a board whose SMI pins drive motors. */
    bool dry_run;
    /* Bidirectional DShot (see the top of this file for what it needs).
     * Frames go out inverted (idle high) and the pins get pull-ups until
     * dshot_exit().
     * dshot_send() loads the frame into the SMI FIFO and starts it; a DMA
     * channel runs the rest of the cycle in hardware: the pins turned into
     * inputs the moment the frame ends, the ESC replies sampled into memory,
     * the pins back to driving high. dshot_bidir_collect() hands over the
     * samples. DshotInfo.cycle_ns says how long a cycle takes. */
    bool bidir;
    /* Bidirectional only. Time between reply samples; 0 spreads the speed's
     * samples over its reply window (the table at DSHOT_REPLY_MAX). */
    int  reply_sample_ns;
    /* Bidirectional only. Legacy DMA channel 1-14 (1-10 on a BCM2711);
     * 0 = ESC_DMA_CHANNEL. Init refuses a channel that is already running. */
    int  dma_channel;
    /* Bidirectional only. How long dshot_bidir_collect*() may wait for a
     * cycle that has not ended yet before it gives up and returns -2. For a
     * caller whose sends come close to cycle_ns apart with some jitter: a
     * short wait then costs less than the skipped frame that follows -2.
     * 0 = do not wait. */
    int  wait_ns;
} DshotConfig;

/* The reply window opens as the pins turn into inputs, a few microseconds
 * after the frame. The ESC starts about 30 us after the frame at every speed
 * (Bluejay 0.21 uses one start delay for all of them) and sends 21 bits at
 * 5/4 of the command rate, so the window and its samples depend on the speed:
 *                window  samples  per reply bit  21 bits take
 *     DShot150   170 us    128        4.0          112 us
 *     DShot300   105 us    160        4.1           56 us   Bluejay: first edge ~30 us in
 *     DShot600    64 us    192        4.0           28 us   a cycle fits 8 kHz
 *     DShot1200   52 us    256        3.3           14 us   DSHOT_REPLY_MAX
 * The environment variables DSHOT_REPLY_WINDOW_NS and DSHOT_REPLY_SAMPLES
 * override them while tuning. DshotInfo reports what was set up. */
#define DSHOT_REPLY_MAX        256      /* most samples a window can have */
#define DSHOT_REPLY_EDGES_MAX  40       /* level changes kept per motor (a reply has up to 22) */

/* A reply window as level changes rather than samples. */
typedef struct {
    int      n_samples;                       /* samples in the window */
    uint8_t  first_level[DSHOT_MAX_MOTORS];   /* line level at the start */
    uint8_t  n_edges[DSHOT_MAX_MOTORS];
    bool     overflow[DSHOT_MAX_MOTORS];      /* more changes than DSHOT_REPLY_EDGES_MAX */
    uint16_t edge[DSHOT_MAX_MOTORS][DSHOT_REPLY_EDGES_MAX];   /* sample index of each change */
} DshotReplyEdges;

typedef struct {
    /* fixed at init */
    int      width;             /* 8, 16 or 18: narrowest reaching every pin */
    int      samples_per_word;
    int      samples_per_bit;
    int      frame_samples;
    int      frame_words;
    int      fifo_words;        /* words the FIFO takes before TXD drops */
    int      fifo_capacity;     /* words it takes before it flags an overflow */
    int      len_units;         /* value SMI_L needs for one frame */
    int      clk_divi, setup, strobe, hold;
    uint32_t periph_base;
    uint32_t plld_hz;
    uint32_t sample_ps;         /* one SMI cycle as programmed */
    uint32_t bit_ns;            /* one DShot bit as generated */
    uint32_t t0h_ns, t1h_ns;    /* high time of a 0 and of a 1 as generated */
    uint32_t frame_ns;          /* 16 bits as generated */
    uint32_t selftest_ns;       /* measured START-to-idle time of one frame */
    /* bidirectional only, fixed at init */
    int      reply_samples;     /* samples per reply window */
    int      reply_setup, reply_strobe, reply_hold;
    uint32_t reply_sample_ps;
    int      dma_channel;
    int      pad_words;         /* idle words after the frame */
    /* The chain waits for the frame and its pad to have gone out before it
     * turns the pins into inputs: turn_reads DMA reads of an SMI register,
     * each read_ps long as timed at init. turn_reads grows with early_turns. */
    int      turn_reads;
    uint32_t read_ps;
    /* One cycle as timed at init, from the call to dshot_send() until the
     * DMA chain has ended (frame, reply window, back to write mode). Sends
     * closer together than this find the last cycle still running. */
    uint32_t cycle_ns;
    /* running counters */
    uint32_t sends;
    uint32_t busy_skips;        /* send found the previous frame still going out */
    uint32_t fifo_errors;       /* SMI flagged a FIFO or settings error */
    uint32_t stall_recover;     /* SMI was reset because it never went idle */
    uint32_t collects;          /* reply windows read out */
    uint32_t reply_dropped;     /* windows lost: overwritten by a send before
                                   collect, or ended in a stall or a DMA error */
    uint32_t dma_errors;        /* DMA channel flagged an error */
    uint32_t waits;             /* collects that waited for the cycle to end (wait_ns) */
    uint32_t wait_max_ns;       /* the longest of those waits */
    uint32_t early_turns;       /* pins turned around with the SMI still sending */
} DshotInfo;

/*
 * Map the registers, set up the SMI clock and timing, measure the FIFO,
 * self-test an all-low frame, then switch the pins to the SMI function
 * (unless dry_run). gpios[] are GPIO 8-25, count 1-DSHOT_MAX_MOTORS.
 * Returns 0 / -1 with the reason on stderr, also while initialised already
 * (dshot_exit() first). The pins only become SMI outputs once every check
 * has passed; a failure leaves them untouched or as plain outputs driven low.
 */
int  dshot_init(const int *gpios, int count, const DshotConfig *cfg);

/* Wait for the frame in flight, return the pins to plain outputs driven low,
 * with the pulls they had before a bidirectional init, then stop the SMI and
 * its clock. */
void dshot_exit(void);

/*
 * Send one frame. values[] are DShot values (0-2047) in the init gpios[]
 * order; the checksum is added here. No syscalls, so it can be called from a
 * real-time thread. Returns
 *    0  frame loaded and started (it is on the wire for frame_ns)
 *   -1  not initialised / bad argument
 *   -2  the previous frame is still going out; nothing was sent
 */
int  dshot_send(const uint16_t *values);

/* Same, with the telemetry bit set in the frames of the motors in telem_mask
 * (bit m = motor m). DShot commands (values 1-47) need it: Bluejay drops a
 * command without it. Plain DShot ESCs answer it on their serial telemetry
 * wire. */
int  dshot_send_telem(const uint16_t *values, uint32_t telem_mask);

/* DShot commands that switch Extended DShot Telemetry on and off. An ESC
 * takes them with its motor stopped and after several in a row. */
#define DSHOT_CMD_EDT_ON   13
#define DSHOT_CMD_EDT_OFF  14

/* Same as dshot_send(), but frames[] are the 16 bits to put on the wire as
 * they are, MSB first. For test patterns. */
int  dshot_send_raw(const uint16_t *frames);

/* Whether a frame is still going out. A register read, no syscalls. */
bool dshot_busy(void);

/* Level of GPIO 0-31 as the pads see it, whatever function drives them. */
uint32_t dshot_read_pins(void);

/*
 * Bidirectional only. The reply window of the last frame: level[m][i] is
 * motor m's line at sample i (init gpios[] order), reply_sample_ps apart,
 * starting a few microseconds after the frame. Decode with
 * dshot_telem_decode_samples(). Returns
 *    n  samples per motor (reply_samples)
 *    0  nothing new since the last collect, or the window was lost
 *       (reply_dropped)
 *   -2  the cycle is still running (after waiting up to wait_ns for it)
 *   -1  not initialised in bidirectional mode
 * A dshot_send() before collect overwrites the window (reply_dropped),
 * unless a collect found that cycle still running: the send then keeps the
 * window (dshot_bidir_kept()), and the next collect returns it at once, the
 * one after that the window of the frame the send put out. So collect until
 * it returns 0 or less, or take the kept window right after the send, while
 * the frame goes out.
 */
int  dshot_bidir_collect(uint8_t level[][DSHOT_REPLY_MAX]);

/* The same window, as each motor's level changes. Much cheaper than the
 * samples: it is what the ESC layer uses every frame. Decode with
 * dshot_telem_decode_edges(). Same return values. */
int  dshot_bidir_collect_edges(DshotReplyEdges *edges);

/* Whether the last dshot_send() kept the window of the frame before it for
 * the next collect. */
bool dshot_bidir_kept(void);

void dshot_get_info(DshotInfo *info);

/* Print the live SMI/clock registers and the counters. */
void dshot_dump(void);

#endif /* DSHOT_H */
