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

#ifndef DSHOT_TELEM_H
#define DSHOT_TELEM_H

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * dshot_telem — bidirectional DShot: the inverted command frame and the
 * ESC's reply
 * =========================================================================
 * Pure functions with no hardware access, so they build and test anywhere.
 *
 * Bidirectional DShot inverts the command: the line idles high, every bit
 * starts with a low pulse, and the CRC is inverted. An ESC that sees this
 * answers on the same wire about 30 us after the frame ends with 21 bits at
 * 5/4 of the command bit rate (DShot300: 375 kbit/s, 2.67 us per bit):
 *
 *   16-bit word = 12-bit data, 4-bit CRC (~(d ^ d>>4 ^ d>>8) & 0xF)
 *   -> 4 nibbles, each mapped to a 5-bit GCR code       = 20 bits
 *   -> sent as level changes (1 = change) behind a start bit = 21 bits
 *
 * The 12 data bits are either an eRPM period, eeem mmmm mmmm = m << e us
 * per electrical revolution (0xFFF = stopped), or, with Extended DShot
 * Telemetry, pppp vvvv vvvv: type p (even, 2-14) and an 8-bit value.
 * A period frame never has bit 8 clear with a nonzero exponent, which is
 * what tells the two apart.
 * ========================================================================= */

#define DSHOT_TELEM_BITS      21

typedef enum {
    DSHOT_TELEM_ERPM = 1,
    DSHOT_TELEM_EDT  = 2,
} DshotTelemKind;

/* Extended DShot Telemetry types (the high nibble of the 12 data bits). The
 * ESC sends them only once DShot command 13 has turned EDT on, each in place
 * of an eRPM reply now and then; which ones and how often is the firmware's
 * choice. */
enum {
    DSHOT_EDT_TEMPERATURE = 0x2,    /* deg C */
    DSHOT_EDT_VOLTAGE     = 0x4,    /* 0.25 V steps */
    DSHOT_EDT_CURRENT     = 0x6,    /* A */
    DSHOT_EDT_DEBUG1      = 0x8,    /* the firmware's own meaning */
    DSHOT_EDT_DEBUG2      = 0xA,
    DSHOT_EDT_STRESS      = 0xC,    /* 0-255 */
    DSHOT_EDT_STATUS      = 0xE,    /* bit 7 alert, 6 warning, 5 error, 3-0 max stress */
};

/* The ESC answers EDT on (command 13) with a status frame of value 0, and
 * EDT off (command 14) with this one. */
#define DSHOT_EDT_OFF_DATA  0xEFF

typedef struct {
    DshotTelemKind kind;
    uint16_t data12;        /* the 12 data bits as received */
    uint32_t period_us;     /* ERPM: us per electrical revolution, 0 = stopped */
    uint32_t erpm;          /* ERPM: electrical rpm, 0 = stopped */
    int      edt_type;      /* EDT: DSHOT_EDT_* */
    int      edt_value;     /* EDT: raw 8-bit value */
} DshotTelem;

typedef enum {
    DSHOT_TELEM_OK          =  0,
    DSHOT_TELEM_NO_REPLY    = -1,   /* no falling edge in the samples */
    DSHOT_TELEM_BAD_LENGTH  = -2,   /* edges do not add up to 21 bits */
    DSHOT_TELEM_BAD_GCR     = -3,   /* a 5-bit group is not a GCR code */
    DSHOT_TELEM_BAD_CRC     = -4,
} DshotTelemStatus;

/* The command frame for bidirectional DShot: 11-bit value, telemetry-request
 * bit, inverted CRC. Sent with the line levels inverted (idle high). */
uint16_t dshot_frame_bidir(uint16_t value, bool telemetry_request);

/* The 16-bit reply word for 12 data bits (CRC appended). */
uint16_t dshot_telem_word(uint16_t data12);

/* The 20-bit GCR code for a 16-bit reply word, and the 21 line levels
 * (start bit first, 1 = high) the ESC puts on the wire for it. Used to build
 * test signals. */
uint32_t dshot_telem_gcr(uint16_t word);
uint32_t dshot_telem_levels(uint32_t gcr20);

/* Decode a 20-bit GCR code into the 16-bit word and then the telemetry. */
int dshot_telem_decode_gcr(uint32_t gcr20, DshotTelem *out);

/*
 * Decode one reply from line samples.
 *   level[i]   : the pin level at sample i (0/1), oldest first
 *   n          : number of samples
 *   sample_ns  : time between samples
 *   bit_ns     : nominal reply bit time (DShot300: 2666.7 ns)
 * The reply starts at the first falling edge. Run lengths between edges are
 * rounded to whole bits, so the ESC's own clock may be off by a few percent
 * and samples only need to be about three times faster than the bits.
 * Returns DSHOT_TELEM_OK or a negative DshotTelemStatus.
 */
int dshot_telem_decode_samples(const uint8_t *level, int n, double sample_ns,
                               double bit_ns, DshotTelem *out);

#define DSHOT_TELEM_SAMPLES_MAX  1024   /* longest level[] decode_samples takes */

/*
 * The same from the level changes alone, which is what dshot.h
 * dshot_bidir_collect_edges() gives and costs far less than walking every
 * sample. first_level is the line before change[0]; change[] are the sample
 * indices where it flips, in order.
 */
int dshot_telem_decode_edges(int first_level, const uint16_t *change, int n_change,
                             double sample_ns, double bit_ns, DshotTelem *out);

/*
 * For decoding every frame: everything that depends only on the sample and
 * bit times, worked out once (dshot_telem_timing), then
 * dshot_telem_decode_timed() per reply. Same results as decode_edges, at
 * about a tenth of the cost: working the timing out is most of what
 * decode_edges spends.
 */
#define DSHOT_TELEM_GUESSES  5     /* ESC clock guesses: nominal, +-3 %, +-5 % */
#define DSHOT_TELEM_GAP_MAX  64    /* longest gap between edges, in samples, looked up */

typedef struct {
    int     span;                                          /* samples in 21 bits + 2 */
    uint8_t len[DSHOT_TELEM_GUESSES][DSHOT_TELEM_GAP_MAX];  /* bits in a gap of d samples */
} DshotTelemTiming;

void dshot_telem_timing(DshotTelemTiming *t, double sample_ns, double bit_ns);
int  dshot_telem_decode_timed(const DshotTelemTiming *t, int first_level,
                              const uint16_t *change, int n_change, DshotTelem *out);

/* Reply bit time for a command speed in kbit/s. */
static inline double dshot_telem_bit_ns(int kbit)
{
    return 1e6 / (kbit * 1.25);
}

#endif /* DSHOT_TELEM_H */
