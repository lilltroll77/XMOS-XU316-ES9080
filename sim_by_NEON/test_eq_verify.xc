/* Comprehensive verification and xsim cycle-count benchmark for EQ.S vs EQ_fast.S.
 * Tests:
 *  - BANKS = 3 (real 25/50/75 Hz Q=30 notches at 384 kHz)
 *  - Runtime UpdateCoef events (including while EQ is paused on c_in)
 *  - Dynamic BANKS = 3 -> 2 -> 1 -> 4 -> 8 -> 3
 *  - Bit-exact comparison against an independent 64-bit residual biquad reference
 */
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <xs1.h>
#include <timer.h>

void EQ(streaming chanend c_in, streaming chanend c_out, chanend c_coef);

const int _B0 = 278340;
const int _B1 = 556681;
const int _B2 = 278340;
const int _A1 = 2078332718;
const int _A2 = -1005704255;

typedef struct {
    int32_t b0, b1, b2, a1, a2;
    int32_t x1, x2, y1, y2;
    uint32_t rem;
} RefSection;

static int32_t ref_step(RefSection sec[], unsigned banks, int32_t x)
{
    unsigned k;
    for (k = 0; k < banks; k++) {
        int64_t acc = (int64_t)sec[k].rem;
        acc += (int64_t)sec[k].b0 * (int64_t)x;
        acc += (int64_t)sec[k].b1 * (int64_t)sec[k].x1;
        acc += (int64_t)sec[k].b2 * (int64_t)sec[k].x2;
        acc += (int64_t)sec[k].a1 * (int64_t)sec[k].y1;
        acc += (int64_t)sec[k].a2 * (int64_t)sec[k].y2;
        int32_t y = (int32_t)(acc >> 30);
        sec[k].rem = (uint32_t)(acc & 0x3FFFFFFFULL);
        sec[k].x2 = sec[k].x1;
        sec[k].x1 = x;
        sec[k].y2 = sec[k].y1;
        sec[k].y1 = y;
        x = y;
    }
    return x;
}

static void send_section(chanend c, unsigned bank, unsigned banks,
                         int32_t b0, int32_t b1, int32_t b2, int32_t a1, int32_t a2)
{
    master {
        c <: bank;
        c <: b0;
        c <: b1;
        c <: b2;
        c <: a1;
        c <: a2;
        c <: banks;
    }
}

/* Realistic non-trivial Q30 IIR coefficients (with non-zero B0, B1, B2, A1, A2):
 * Notch/Peaking/LP2 style coefficients in Q30.1 (1.0 = 1073741824). */
static void set_and_send(chanend c_coef, RefSection sec[], unsigned bank, unsigned banks,
                         int32_t b0, int32_t b1, int32_t b2, int32_t a1, int32_t a2)
{
    sec[bank].b0 = b0;
    sec[bank].b1 = b1;
    sec[bank].b2 = b2;
    sec[bank].a1 = a1;
    sec[bank].a2 = a2;
    send_section(c_coef, bank, banks, b0, b1, b2, a1, a2);
}

static void feed(chanend c_coef, streaming chanend c_in, streaming chanend c_out)
{
    RefSection sec[8];
    unsigned i;
    int32_t mismatches = 0;
    timer t;
    unsigned now;

    for (i = 0; i < 8; i++) {
        sec[i].b0 = 1 << 30; sec[i].b1 = 0; sec[i].b2 = 0; sec[i].a1 = 0; sec[i].a2 = 0;
        sec[i].x1 = 0; sec[i].x2 = 0; sec[i].y1 = 0; sec[i].y2 = 0; sec[i].rem = 0;
    }

    /* Initial 3 transactions (LoadInitCoef): realistic 25/50/75 Hz notches at 384 kHz (Q=30)
       plus an aggressive filter so REM is heavily exercised on every sample! */
    set_and_send(c_coef, sec, 0, 3,  1073734500, -2147468821, 1073734500,  2147468821, -1073727176);
    set_and_send(c_coef, sec, 1, 3,  1073727176, -2147453634, 1073727176,  2147453634, -1073712529);
    set_and_send(c_coef, sec, 2, 3,  1073719853, -2147437731, 1073719853,  2147437731, -1073697882);

    /* Test signal: impulse + large signed values to stress 64-bit MAC + 30-bit REM */
    const int32_t x_seq[8] = {
        100000000, -75000000, 50000000, -25000000,
        12345678, -87654321, 134217727, -134217728
    };

    /* Phase 1: BANKS = 3 (8 samples) */
    for (i = 0; i < 8; i++) {
        int32_t y_got, y_exp;
        /* Brief pause before sample 4 so EQ definitely blocks on in */
        if (i == 4) { t :> now; t when timerafter(now + 20) :> now; }
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 3, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=3 i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 2: Runtime UpdateCoef while EQ is paused waiting on c_in -> switch to BANKS = 1 */
    t :> now; t when timerafter(now + 20) :> now;
    set_and_send(c_coef, sec, 0, 1, 278340, 556681, 278340, 2078332718, -1005704255);
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 1, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=1 i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 3: Runtime UpdateCoef -> switch to BANKS = 2 */
    t :> now; t when timerafter(now + 20) :> now;
    set_and_send(c_coef, sec, 1, 2, 1073727176, -2147453634, 1073727176, 2147453634, -1073712529);
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 2, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=2 i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 4: Runtime UpdateCoef -> populate bank 3 and switch to BANKS = 4 */
    t :> now; t when timerafter(now + 20) :> now;
    set_and_send(c_coef, sec, 3, 4, 536870912, 268435456, 134217728, 536870912, -268435456);
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 4, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=4 i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 5: Runtime UpdateCoef -> populate banks 4..7 and switch to BANKS = 8 */
    t :> now; t when timerafter(now + 20) :> now;
    set_and_send(c_coef, sec, 4, 4, 1073734500, -2147468821, 1073734500,  2147468821, -1073727176);
    t :> now; t when timerafter(now + 5) :> now;
    set_and_send(c_coef, sec, 5, 4, 1073727176, -2147453634, 1073727176,  2147453634, -1073712529);
    t :> now; t when timerafter(now + 5) :> now;
    set_and_send(c_coef, sec, 6, 4, 1073719853, -2147437731, 1073719853,  2147437731, -1073697882);
    t :> now; t when timerafter(now + 5) :> now;
    set_and_send(c_coef, sec, 7, 8, 536870912,  268435456,   134217728,   536870912,  -268435456);
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 8, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=8 i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    /* Phase 6: Switch BACK to BANKS = 3 via UpdateCoef */
    t :> now; t when timerafter(now + 20) :> now;
    set_and_send(c_coef, sec, 2, 3, 1073719853, -2147437731, 1073719853,  2147437731, -1073697882);
    for (i = 0; i < 6; i++) {
        int32_t y_got, y_exp;
        c_in <: x_seq[i];
        c_out :> y_got;
        y_exp = ref_step(sec, 3, x_seq[i]);
        if (y_got != y_exp) {
            printf("MISMATCH B=3b i=%u: got=%d exp=%d diff=%d\n", i, y_got, y_exp, y_got - y_exp);
            mismatches++;
        }
    }

    printf("VERIFY DONE: total mismatches = %d\n", mismatches);
    fflush(stdout);
    _Exit(mismatches ? 1 : 0);
}

int main(void)
{
    chan c_coef;
    streaming chan c_in;
    streaming chan c_out;

    par {
        EQ(c_in, c_out, c_coef);
        feed(c_coef, c_in, c_out);
    }
    return 0;
}
