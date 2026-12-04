/* Hardware-accurate xsim verification & latency benchmark for DCF.S vs DCF_fast.S.
 *
 * Uses a real `in buffered port:32 p_adc` clocked at 25 MHz BCLK (64 BCLK = 2.56 us
 * = 390.625 kHz stereo I2S, slightly stricter than 384 kHz!) and compares Dcf output
 * bit-for-bit against an independent 64-bit Figure 4 reference:
 *   U_OUT(n) = F( X(n) - k * I_OUT(n) ) + G( I_OUT(n) )
 *
 * Compile with -DTEST_FAST to also run runtime GAIN (k) & back-to-back UpdateCoef tests
 * supported by DCF_fast.S.
 */
#include <platform.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <xclib.h>
#include <xs1.h>
#include <timer.h>

void Dcf(streaming chanend c_I2S,
         streaming chanend c_Audio,
         chanend c_N,
         in buffered port:32 p,
         unsigned t);

/* Seed coefficients (same symbols as eq_seed.xc + DCF.h) */
const int _B0 = 278340;
const int _B1 = 556681;
const int _B2 = 278340;
const int _A1 = 2078332718;
const int _A2 = -1005704255;
const int _GAIN = 0x40000000; /* k = +1.0 in Q30 */

on tile[0]: clock clk_i2s = XS1_CLKBLK_1;
on tile[0]: in buffered port:32 p_adc = PORT_ADC_DATA;

typedef struct {
    int32_t b0, b1, b2, a1, a2;
    int32_t x1, x2, y1, y2;
    uint32_t rem;
} RefSection;

static int32_t ref_sos_cascade(RefSection sec[], unsigned start, unsigned count, int32_t x)
{
    unsigned k;
    for (k = 0; k < count; k++) {
        unsigned idx = start + k;
        int64_t acc = (int64_t)sec[idx].rem;
        acc += (int64_t)sec[idx].b0 * (int64_t)x;
        acc += (int64_t)sec[idx].b1 * (int64_t)sec[idx].x1;
        acc += (int64_t)sec[idx].b2 * (int64_t)sec[idx].x2;
        acc += (int64_t)sec[idx].a1 * (int64_t)sec[idx].y1;
        acc += (int64_t)sec[idx].a2 * (int64_t)sec[idx].y2;
        int32_t y = (int32_t)(acc >> 30);
        sec[idx].rem = (uint32_t)(acc & 0x3FFFFFFFULL);
        sec[idx].x2 = sec[idx].x1;
        sec[idx].x1 = x;
        sec[idx].y2 = sec[idx].y1;
        sec[idx].y1 = y;
        x = y;
    }
    return x;
}

static int32_t ref_dcf_step(RefSection sec[], unsigned gbanks, unsigned fbanks,
                            int32_t gain_k, int32_t x_audio, int32_t i_cur)
{
    int32_t y_g = ref_sos_cascade(sec, 0, gbanks, i_cur);
    int64_t ki = (int64_t)i_cur * (int64_t)gain_k;
    int32_t ki_q30 = (int32_t)(ki >> 30);
    int32_t e = x_audio - ki_q30;
    int32_t y_f = ref_sos_cascade(sec, gbanks, fbanks, e);
    return y_f + y_g;
}

static void send_dcf_coef(chanend c_coef, unsigned bank,
                          int32_t b0, int32_t b1, int32_t b2, int32_t a1, int32_t a2,
                          unsigned gbanks, unsigned fbanks)
{
    master {
        c_coef <: bank;
        c_coef <: b0;
        c_coef <: b1;
        c_coef <: b2;
        c_coef <: a1;
        c_coef <: a2;
        c_coef <: gbanks;
        c_coef <: fbanks;
    }
}

static void host_driver(chanend c_coef, streaming chanend c_audio, streaming chanend c_i2s,
                        int32_t i_const)
{
    RefSection sec[32];
    unsigned i;
    int32_t gain_k = _GAIN;
    unsigned gbanks = 16;
    unsigned fbanks = 3;
    int mismatches = 0;

    for (i = 0; i < 32; i++) {
        sec[i].b0 = 0; sec[i].b1 = 0; sec[i].b2 = 0; sec[i].a1 = 0; sec[i].a2 = 0;
        sec[i].x1 = 0; sec[i].x2 = 0; sec[i].y1 = 0; sec[i].y2 = 0; sec[i].rem = 0;
    }
    for (i = 0; i < gbanks + fbanks; i++) {
        sec[i].b0 = _B0; sec[i].b1 = _B1; sec[i].b2 = _B2;
        sec[i].a1 = _A1; sec[i].a2 = _A2;
    }

    const int32_t x_seq[8] = {
        50000000, -40000000, 30000000, -20000000,
        12345678, -23456789, 60000000, -60000000
    };

    /* Phase 1: Default startup G=16, F=3 (19 sections total!) over 6 frames */
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_audio <: x_seq[i];
        c_i2s :> y_got;
        y_exp = ref_dcf_step(sec, gbanks, fbanks, gain_k, x_seq[i], i_const);
        if (y_got != y_exp) {
            printf("MISMATCH P1(G16,F3) i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 2: Runtime UpdateCoef — update G section 0 (adaptive G) while G=16, F=3 */
    {
        int32_t nb0 = 1073734500, nb1 = -2147468821, nb2 = 1073734500, na1 = 2147468821, na2 = -1073727176;
        sec[0].b0 = nb0; sec[0].b1 = nb1; sec[0].b2 = nb2; sec[0].a1 = na1; sec[0].a2 = na2;
        send_dcf_coef(c_coef, 0, nb0, nb1, nb2, na1, na2, gbanks, fbanks);
    }
    for (i = 0; i < 4; i++) {
        int32_t y_got, y_exp;
        c_audio <: x_seq[i + 2];
        c_i2s :> y_got;
        y_exp = ref_dcf_step(sec, gbanks, fbanks, gain_k, x_seq[i + 2], i_const);
        if (y_got != y_exp) {
            printf("MISMATCH P2(G16,F3 upd) i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

#ifdef TEST_FAST
    /* Phase 3: Runtime UpdateCoef — update GAIN k to -0.5 (Q30 = -0x20000000) via bank=32,
       AND back-to-back update F section 16 (bank=16) without waiting! */
    gain_k = -0x20000000;
    send_dcf_coef(c_coef, 32, gain_k, 0, 0, 0, 0, gbanks, fbanks);
    {
        int32_t fb0 = 536870912, fb1 = 268435456, fb2 = 134217728, fa1 = 536870912, fa2 = -268435456;
        sec[16].b0 = fb0; sec[16].b1 = fb1; sec[16].b2 = fb2; sec[16].a1 = fa1; sec[16].a2 = fa2;
        send_dcf_coef(c_coef, 16, fb0, fb1, fb2, fa1, fa2, gbanks, fbanks);
    }
    for (i = 0; i < 4; i++) {
        int32_t y_got, y_exp;
        c_audio <: x_seq[i];
        c_i2s :> y_got;
        y_exp = ref_dcf_step(sec, gbanks, fbanks, gain_k, x_seq[i], i_const);
        if (y_got != y_exp) {
            printf("MISMATCH P3(k=-0.5,F0 upd) i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 4: Switch dynamically to compact G=3, F=3 (6 sections total) */
    gbanks = 3; fbanks = 3;
    {
        int32_t nb0 = 1073727176, nb1 = -2147453634, nb2 = 1073727176, na1 = 2147453634, na2 = -1073712529;
        sec[3].b0 = nb0; sec[3].b1 = nb1; sec[3].b2 = nb2; sec[3].a1 = na1; sec[3].a2 = na2;
        send_dcf_coef(c_coef, 3, nb0, nb1, nb2, na1, na2, gbanks, fbanks);
    }
    for (i = 0; i < 4; i++) {
        int32_t y_got, y_exp;
        c_audio <: x_seq[i + 4];
        c_i2s :> y_got;
        y_exp = ref_dcf_step(sec, gbanks, fbanks, gain_k, x_seq[i + 4], i_const);
        if (y_got != y_exp) {
            printf("MISMATCH P4(G3,F3) i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 5: Switch dynamically to G=1, F=1 (2 sections total) */
    gbanks = 1; fbanks = 1;
    send_dcf_coef(c_coef, 32, 0x40000000, 0, 0, 0, 0, gbanks, fbanks);
    gain_k = 0x40000000;
    for (i = 0; i < 4; i++) {
        int32_t y_got, y_exp;
        c_audio <: x_seq[i];
        c_i2s :> y_got;
        y_exp = ref_dcf_step(sec, gbanks, fbanks, gain_k, x_seq[i], i_const);
        if (y_got != y_exp) {
            printf("MISMATCH P5(G1,F1) i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }
#endif

    printf("DCF VERIFY DONE: mismatches = %d\n", mismatches);
    fflush(stdout);
    _Exit(mismatches ? 1 : 0);
}

static void run_on_tile0(void)
{
    chan c_coef;
    streaming chan c_audio;
    streaming chan c_i2s;
    unsigned t;
    unsigned dummy;

    /* 25 MHz BCLK = 64 BCLKs / 2.56 us = 390.625 kHz (stricter than 384 kHz!).
       Pull-up drives undriven p_adc pin high -> raw 0xFFFFFFFF -> I_OUT = -256. */
    configure_clock_rate(clk_i2s, 100, 4);
    configure_in_port(p_adc, clk_i2s);
    set_port_pull_up(p_adc);
    clearbuf(p_adc);
    start_clock(clk_i2s);
    p_adc :> dummy @ t;
    int32_t i_const = (int32_t)(bitrev(dummy) & 0xFFFFFF00);
    printf("ADC port sample in xsim = 0x%08x (I_OUT = %d)\n", dummy, i_const);
    fflush(stdout);
    /* Re-read current port time AFTER printf so t + 97 is cleanly in the future! */
    clearbuf(p_adc);
    p_adc :> dummy @ t;

    par {
        Dcf(c_i2s, c_audio, c_coef, p_adc, t);
        host_driver(c_coef, c_audio, c_i2s, i_const);
    }
}

int main(void)
{
    par {
        on tile[0]: run_on_tile0();
    }
    return 0;
}
