/*
 * dshot_telem_test — host test of the bidirectional DShot reply decoder.
 *
 * Builds replies the way an ESC puts them on the wire, samples them like the
 * SMI would (with an ESC clock off by a few percent, edge jitter and a random
 * sampling phase) and checks that every one decodes back to what was sent.
 * Also checks that noise and an idle line are not taken for replies.
 *
 *   make dshot_telem_test && ./dshot_telem_test
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dshot_telem.h"

#define MAX_SAMPLES 4096

static double s_rand01(void) { return rand() / (RAND_MAX + 1.0); }

/* Sample the reply for 12 data bits. Returns the sample count. */
static int s_synth(uint16_t data12, double sample_ns, double bit_ns,
                   double clock_err, double jitter_ns, uint8_t *lv)
{
    uint32_t levels = dshot_telem_levels(dshot_telem_gcr(dshot_telem_word(data12)));

    double pre  = 5000.0 + 30000.0 * s_rand01();
    double bit  = bit_ns * (1.0 + clock_err);
    double edge_t[DSHOT_TELEM_BITS + 1];
    int    edge_l[DSHOT_TELEM_BITS + 1];
    int    n_edge = 0, level = 1;
    for (int i = 20; i >= 0; i--) {
        int l = (levels >> i) & 1;
        if (l != level) {
            edge_t[n_edge] = pre + (20 - i) * bit + jitter_ns * (2 * s_rand01() - 1);
            edge_l[n_edge] = l;
            n_edge++;
            level = l;
        }
    }
    if (level == 0) {                       /* back to idle */
        edge_t[n_edge] = pre + 21 * bit + jitter_ns * (2 * s_rand01() - 1);
        edge_l[n_edge] = 1;
        n_edge++;
    }

    double total = pre + 21 * bit + 30000.0;
    double phase = sample_ns * s_rand01();
    int    n = (int)((total - phase) / sample_ns);
    if (n > MAX_SAMPLES) n = MAX_SAMPLES;
    for (int k = 0; k < n; k++) {
        double t = phase + k * sample_ns;
        int    l = 1;
        for (int e = 0; e < n_edge && edge_t[e] <= t; e++) l = edge_l[e];
        lv[k] = (uint8_t)l;
    }
    return n;
}

static int s_check(uint16_t d, const DshotTelem *t)
{
    if (t->data12 != d) return 0;
    if ((d & 0x100) == 0 && (d >> 9) != 0)
        return t->kind == DSHOT_TELEM_EDT && t->edt_type == (d >> 8) &&
               t->edt_value == (d & 0xFF);
    if (t->kind != DSHOT_TELEM_ERPM) return 0;
    if (d == 0xFFF) return t->period_us == 0 && t->erpm == 0;
    return t->period_us == ((uint32_t)(d & 0x1FF) << (d >> 9));
}

int main(void)
{
    int fails = 0;
    srand(12345);

    /* the command frame */
    struct { uint16_t v; bool t; uint16_t want; } fr[] = {
        { 0,    false, 0x000F },
        { 13,   true,  0x01B5 },        /* EDT on: telemetry bit set */
        { 48,   false, (uint16_t)((48 << 5) | (~((48 << 1) ^ ((48 << 1) >> 4) ^ ((48 << 1) >> 8)) & 0xF)) },
        { 2047, false, (uint16_t)((2047 << 5) | (~((2047 << 1) ^ ((2047 << 1) >> 4) ^ ((2047 << 1) >> 8)) & 0xF)) },
    };
    for (unsigned i = 0; i < sizeof(fr) / sizeof(fr[0]); i++) {
        uint16_t got = dshot_frame_bidir(fr[i].v, fr[i].t);
        if (got != fr[i].want) {
            printf("FAIL frame %u: 0x%04X, want 0x%04X\n", fr[i].v, got, fr[i].want);
            fails++;
        }
    }

    /* every 12-bit value through the GCR layer alone */
    for (uint32_t d = 0; d < 4096; d++) {
        DshotTelem t;
        uint32_t gcr = dshot_telem_gcr(dshot_telem_word((uint16_t)d));
        if (dshot_telem_decode_gcr(gcr, &t) != DSHOT_TELEM_OK || !s_check((uint16_t)d, &t)) {
            printf("FAIL gcr d=0x%03X\n", d);
            fails++;
        }
    }

    /* sampled replies, at every speed and by samples per reply bit (the
     * windows of dshot.h take 4, or 3.3 at DShot1200), with the edges
     * jittered by 5.6 % of a bit (150 ns at DShot300) */
    const int    speeds[] = { 150, 300, 600, 1200 };
    const double per_bit[] = { 8.0, 5.33, 4.0, 3.33, 2.963 };
    const double errs[]    = { -0.04, -0.02, 0.0, 0.02, 0.04 };
    uint8_t lv[MAX_SAMPLES];
    printf("wrong of 4096 replies, by ESC clock error:\n");
    for (unsigned s = 0; s < sizeof(speeds) / sizeof(speeds[0]); s++) {
        const double bit_ns = dshot_telem_bit_ns(speeds[s]);
        for (unsigned r = 0; r < sizeof(per_bit) / sizeof(per_bit[0]); r++) {
            double sample_ns = bit_ns / per_bit[r];
            bool   flagged   = false;
            printf("DShot%-4d %.2f per bit (%6.1f ns):", speeds[s], per_bit[r], sample_ns);
            for (unsigned e = 0; e < sizeof(errs) / sizeof(errs[0]); e++) {
                int bad = 0;
                for (uint32_t d = 0; d < 4096; d++) {
                    int n = s_synth((uint16_t)d, sample_ns, bit_ns, errs[e],
                                    0.05625 * bit_ns, lv);
                    DshotTelem t;
                    int rc = dshot_telem_decode_samples(lv, n, sample_ns, bit_ns, &t);
                    if (rc != DSHOT_TELEM_OK || !s_check((uint16_t)d, &t)) bad++;
                }
                printf("  %+.0f%% %4d", 100 * errs[e], bad);
                /* at every rate here, +-2 % clock must be clean */
                if (bad && errs[e] >= -0.02 && errs[e] <= 0.02) {
                    fails++;
                    flagged = true;
                }
            }
            printf("%s\n", flagged ? "  <--" : "");
        }
    }

    const double bit_ns = dshot_telem_bit_ns(300);

    /* an idle line is no reply */
    memset(lv, 1, sizeof(lv));
    if (dshot_telem_decode_samples(lv, 200, 800.0, bit_ns, NULL) != DSHOT_TELEM_NO_REPLY) {
        printf("FAIL idle line\n");
        fails++;
    }

    /* noise: how often does a random line pass GCR and CRC */
    int ok_noise = 0, n_noise = 20000;
    for (int k = 0; k < n_noise; k++) {
        int l = 1;
        for (int i = 0; i < 200; i++) {
            if (s_rand01() < 0.15) l ^= 1;
            lv[i] = (uint8_t)l;
        }
        if (dshot_telem_decode_samples(lv, 200, 800.0, bit_ns, NULL) == DSHOT_TELEM_OK)
            ok_noise++;
    }
    printf("noise taken for a reply: %d / %d (%.2f %%)\n", ok_noise, n_noise,
           100.0 * ok_noise / n_noise);
    if (ok_noise > n_noise / 50) fails++;

    printf(fails ? "FAILED (%d)\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
