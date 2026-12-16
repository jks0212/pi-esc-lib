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

#include <stddef.h>
#include "dshot_telem.h"

static const uint8_t s_gcr_enc[16] = {
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
    0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
};

/* 5-bit code -> nibble, 0xFF = not a code */
static const uint8_t s_gcr_dec[32] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F,
    0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07,
    0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF,
};

uint16_t dshot_frame_bidir(uint16_t value, bool telemetry_request)
{
    uint16_t packet = (uint16_t)(((value & 0x7FF) << 1) | (telemetry_request ? 1 : 0));
    uint16_t crc    = (uint16_t)((~(packet ^ (packet >> 4) ^ (packet >> 8))) & 0x0F);
    return (uint16_t)((packet << 4) | crc);
}

uint16_t dshot_telem_word(uint16_t data12)
{
    data12 &= 0xFFF;
    uint16_t crc = (uint16_t)((~(data12 ^ (data12 >> 4) ^ (data12 >> 8))) & 0x0F);
    return (uint16_t)((data12 << 4) | crc);
}

/* Nibble i (from the low end) becomes 5-bit group i (from the low end). */
uint32_t dshot_telem_gcr(uint16_t word)
{
    uint32_t g = 0;
    for (int i = 0; i < 4; i++)
        g |= (uint32_t)s_gcr_enc[(word >> (4 * i)) & 0xF] << (5 * i);
    return g;
}

/*
 * On the wire the reply is a 21-bit pattern v whose 1s mark the bit slots
 * that begin with a level change: slot 20 is the start bit (idle high ->
 * low, always a change) and slots 19-0 are the GCR code itself. Checked
 * against Bluejay 0.21 on 2026-11-30: a stopped motor answers with runs of
 * 2,1,1,1,2,1,1,1,2,1,1,1,1,1,3,1 bits, which is GCR 0x7BDF9 = 0xFFF0.
 */
uint32_t dshot_telem_levels(uint32_t gcr20)
{
    uint32_t v = (1u << 20) | (gcr20 & 0xFFFFFu);
    uint32_t level = 1, out = 0;
    for (int i = 20; i >= 0; i--) {
        if ((v >> i) & 1u) level ^= 1u;
        out |= level << i;
    }
    return out;
}

/* The four groups looked up at once: a code that is not GCR has bit 7 set
 * in its entry, a nibble never. */
static inline int s_decode_gcr(uint32_t gcr20, DshotTelem *out)
{
    uint32_t n0 = s_gcr_dec[gcr20 & 0x1F];
    uint32_t n1 = s_gcr_dec[(gcr20 >> 5) & 0x1F];
    uint32_t n2 = s_gcr_dec[(gcr20 >> 10) & 0x1F];
    uint32_t n3 = s_gcr_dec[(gcr20 >> 15) & 0x1F];
    if ((n0 | n1 | n2 | n3) & 0x80) return DSHOT_TELEM_BAD_GCR;
    uint32_t word = n0 | (n1 << 4) | (n2 << 8) | (n3 << 12);

    uint32_t sum = word ^ (word >> 8);
    sum ^= sum >> 4;
    if ((sum & 0xF) != 0xF) return DSHOT_TELEM_BAD_CRC;
    if (!out) return DSHOT_TELEM_OK;

    uint32_t d = word >> 4;
    out->data12    = (uint16_t)d;
    out->period_us = 0;
    out->erpm      = 0;
    if ((d & 0x100) == 0 && (d >> 9) != 0) {
        out->kind      = DSHOT_TELEM_EDT;
        out->edt_type  = (int)(d >> 8);
        out->edt_value = (int)(d & 0xFF);
    } else {
        out->kind      = DSHOT_TELEM_ERPM;
        out->edt_type  = 0;
        out->edt_value = 0;
        if (d != 0xFFF) {
            uint32_t period = (d & 0x1FF) << (d >> 9);
            out->period_us = period;
            if (period) out->erpm = 60000000u / period;
        }
    }
    return DSHOT_TELEM_OK;
}

int dshot_telem_decode_gcr(uint32_t gcr20, DshotTelem *out)
{
    return s_decode_gcr(gcr20, out);
}

/* The ESC clock runs a few percent off, and over a 3-bit run that can round
 * to the wrong length. The decoder tries the nominal bit time first, then a
 * little slower and faster; GCR and CRC reject a wrong guess. */
static const double s_clock_guess[DSHOT_TELEM_GUESSES] = { 1.0, 1.03, 0.97, 1.05, 0.95 };

void dshot_telem_timing(DshotTelemTiming *t, double sample_ns, double bit_ns)
{
    t->span = (int)((DSHOT_TELEM_BITS + 2.0) * bit_ns / sample_ns + 0.5);
    for (int g = 0; g < DSHOT_TELEM_GUESSES; g++) {
        double bits_per_sample = sample_ns / (bit_ns * s_clock_guess[g]);
        for (int d = 0; d < DSHOT_TELEM_GAP_MAX; d++) {
            int len = (int)(d * bits_per_sample + 0.5);
            if (len < 1)  len = 1;
            if (len > 31) len = 31;
            t->len[g][d] = (uint8_t)len;
        }
    }
}

/* Run lengths in bits from edge positions, looked up per gap. Returns the
 * 21-bit edge pattern, or 0 when the edges do not add up to a reply. */
static uint32_t s_pattern(const uint16_t *edge, int n_edge, const uint8_t *len_of_gap)
{
    uint32_t v    = 0;
    int      bits = 0;
    for (int k = 1; k < n_edge; k++) {
        int gap = edge[k] - edge[k - 1];
        int len = (gap < DSHOT_TELEM_GAP_MAX) ? len_of_gap[gap] : 31;
        bits += len;
        if (bits > DSHOT_TELEM_BITS) return 0;
        v = (v << len) | (1u << (len - 1));
    }
    /* A reply that ends low closes with the edge back to idle, which then
     * makes up the 21 bits. One that ends high has no closing edge: the last
     * run is whatever is left. */
    int rest = DSHOT_TELEM_BITS - bits;
    if (rest == 0) return v;
    if (rest < 1) return 0;
    v = (v << rest) | (1u << (rest - 1));
    return v;
}

int dshot_telem_decode_timed(const DshotTelemTiming *t, int first_level,
                             const uint16_t *change, int n_change, DshotTelem *out)
{
    if (!t || !change) return DSHOT_TELEM_NO_REPLY;

    /* The reply starts at the first falling edge: change[0] if the line
     * started high, change[1] if it started low. */
    int k0 = first_level ? 0 : 1;
    if (k0 >= n_change) return DSHOT_TELEM_NO_REPLY;
    const uint16_t *edge = &change[k0];
    const int       left = n_change - k0;

    /* Edges inside one reply: 21 bits and the edge back to idle, with room
     * for an ESC clock a few percent slow. The same pass reads the runs at
     * the nominal bit time, the guess that is nearly always right.
     *  - A gap of DSHOT_TELEM_GAP_MAX or more is 31 bits at every guess,
     *    more than a reply holds: no guess can take it.
     *  - Every run is at least a bit, so too many bits at the end means too
     *    many on the way, where s_pattern() stops. */
    const int      end  = edge[0] + t->span;
    const uint8_t *len0 = t->len[0];
    uint32_t v    = 0;
    int      bits = 0;
    int      n_edge = 0;
    if (edge[0] < end) {
        int prev = edge[0];
        for (n_edge = 1; n_edge < left; n_edge++) {
            int at = edge[n_edge];
            if (at >= end) break;
            int gap = at - prev;
            prev = at;
            if (gap >= DSHOT_TELEM_GAP_MAX) return DSHOT_TELEM_BAD_LENGTH;
            int len = len0[gap];
            bits += len;
            v = (v << len) | (1u << (len - 1));
        }
    }
    if (n_edge < 2 || n_edge > DSHOT_TELEM_BITS + 2) return DSHOT_TELEM_BAD_LENGTH;

    int rc = DSHOT_TELEM_BAD_LENGTH;
    if (bits <= DSHOT_TELEM_BITS) {
        int rest = DSHOT_TELEM_BITS - bits;
        if (rest > 0) v = (v << rest) | (1u << (rest - 1));
        rc = s_decode_gcr(v & 0xFFFFFu, out);
        if (rc == DSHOT_TELEM_OK) return rc;
    }
    for (int g = 1; g < DSHOT_TELEM_GUESSES; g++) {
        v = s_pattern(edge, n_edge, t->len[g]);
        if (!v) { rc = DSHOT_TELEM_BAD_LENGTH; continue; }
        rc = s_decode_gcr(v & 0xFFFFFu, out);
        if (rc == DSHOT_TELEM_OK) return rc;
    }
    return rc;
}

int dshot_telem_decode_edges(int first_level, const uint16_t *change, int n_change,
                             double sample_ns, double bit_ns, DshotTelem *out)
{
    if (sample_ns <= 0 || bit_ns <= 0) return DSHOT_TELEM_NO_REPLY;
    DshotTelemTiming t;
    dshot_telem_timing(&t, sample_ns, bit_ns);
    return dshot_telem_decode_timed(&t, first_level, change, n_change, out);
}

int dshot_telem_decode_samples(const uint8_t *level, int n, double sample_ns,
                               double bit_ns, DshotTelem *out)
{
    if (!level || n < 2 || n > DSHOT_TELEM_SAMPLES_MAX) return DSHOT_TELEM_NO_REPLY;

    uint16_t change[DSHOT_TELEM_SAMPLES_MAX];
    int      n_change = 0;
    for (int i = 1; i < n; i++)
        if (level[i] != level[i - 1]) change[n_change++] = (uint16_t)i;
    return dshot_telem_decode_edges(level[0] ? 1 : 0, change, n_change,
                                    sample_ns, bit_ns, out);
}
