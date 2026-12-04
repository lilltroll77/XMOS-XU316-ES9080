/* Benchmark harness compatible with BOTH baseline src/EQ.S and sim/EQ_fast.S
 * (inserts 2 samples between consecutive UpdateCoef calls because baseline EQ.S
 * only re-enables events every 2 samples at SETSTATUSREG).
 * Measures in->out latency for BANKS = 1, 2, 3, 4, 8 in xsim.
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

static void run_samples(streaming chanend c_in, streaming chanend c_out, unsigned n)
{
    unsigned i;
    int32_t y;
    for (i = 0; i < n; i++) {
        c_in <: (int32_t)((i + 1) * 1000);
        c_out :> y;
    }
}

static void feed(chanend c_coef, streaming chanend c_in, streaming chanend c_out)
{
    const int32_t b0 = 1 << 30;
    timer t;
    unsigned now;

    /* Init 3 sections -> BANKS = 3 */
    send_section(c_coef, 0, 3, b0, 0, 0, 0, 0);
    send_section(c_coef, 1, 3, b0, 0, 0, 0, 0);
    send_section(c_coef, 2, 3, b0, 0, 0, 0, 0);
    run_samples(c_in, c_out, 4);

    /* BANKS = 1 */
    t :> now; t when timerafter(now + 10) :> now;
    send_section(c_coef, 0, 1, b0, 0, 0, 0, 0);
    run_samples(c_in, c_out, 4);

    /* BANKS = 2 */
    t :> now; t when timerafter(now + 10) :> now;
    send_section(c_coef, 1, 2, b0, 0, 0, 0, 0);
    run_samples(c_in, c_out, 4);

    /* BANKS = 4 */
    t :> now; t when timerafter(now + 10) :> now;
    send_section(c_coef, 3, 4, b0, 0, 0, 0, 0);
    run_samples(c_in, c_out, 4);

    /* BANKS = 8 */
    t :> now; t when timerafter(now + 10) :> now;
    send_section(c_coef, 7, 8, b0, 0, 0, 0, 0);
    run_samples(c_in, c_out, 4);

    _Exit(0);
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
