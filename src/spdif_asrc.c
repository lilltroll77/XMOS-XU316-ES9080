#include <string.h>
#include <stdint.h>

#include "src.h"
#include "asynchronous_fifo.h"
#include "asrc_timestamp_interpolation.h"
#include "spdif_asrc.h"

#define N_CHANNELS     2
#define N_IN_FRAMES    4
/* S/PDIF is 48 kHz. The library stops at 192 kHz, so the DAC loop
   holds each output sample for two 384 kHz frames. Ticks are 100 MHz. */
#define ASRC_FS_IN    FS_CODE_48
#define ASRC_FS_OUT   FS_CODE_192
/* lib_src interpolation_ticks_2D[FS_CODE_48][FS_CODE_192] = 2083 (48 kHz input period). */
#define INTERP_TICKS  2083
/* Deep enough that catching up the 64-frame S/PDIF ring does not latch
   the FIFO's stop_producing flag. Half of this is the locked delay. */
#define FIFO_DEPTH     256
#define MAX_OUT_FRAMES 32
#define STACK_SAMPLES  128

static asrc_state_t state[N_CHANNELS];
static asrc_ctrl_t ctrl[N_CHANNELS];
static asrc_adfir_coefs_t adfir;
static int stack_mem[N_CHANNELS][STACK_SAMPLES];

static int32_t in_block[N_IN_FRAMES * N_CHANNELS];
static int32_t out_block[MAX_OUT_FRAMES * N_CHANNELS + 8];
static unsigned in_count;
static int32_t last_ts;

static int64_t fifo_storage[ASYNCHRONOUS_FIFO_INT64_ELEMENTS(FIFO_DEPTH, N_CHANNELS)];
static asynchronous_fifo_t *fifo;
static uint64_t fs_ratio;
static int32_t ideal_fs_ratio;

void spdif_asrc_init(void)
{
    unsigned i;
    uint64_t nominal;

    memset(state, 0, sizeof(state));
    memset(ctrl, 0, sizeof(ctrl));
    memset(&adfir, 0, sizeof(adfir));
    memset(stack_mem, 0, sizeof(stack_mem));
    in_count = 0;

    for (i = 0; i < N_CHANNELS; i++) {
        ctrl[i].psState = &state[i];
        ctrl[i].piStack = stack_mem[i];
        ctrl[i].piADCoefs = adfir.iASRCADFIRCoefs;
    }

    nominal = asrc_init(ASRC_FS_IN, ASRC_FS_OUT, ctrl, N_CHANNELS, N_IN_FRAMES, OFF);
    ideal_fs_ratio = (int32_t)((nominal + ((uint64_t)1 << 31)) >> 32);
    fs_ratio = nominal;

    fifo = (asynchronous_fifo_t *)fifo_storage;
    asynchronous_fifo_init(fifo, N_CHANNELS, FIFO_DEPTH);
    asynchronous_fifo_init_PID_fs_codes(fifo, ASRC_FS_IN, ASRC_FS_OUT);
}

void spdif_asrc_input(int32_t left, int32_t right, int32_t timestamp)
{
    unsigned nout;
    unsigned base = in_count * N_CHANNELS;

    in_block[base] = left;
    in_block[base + 1] = right;
    last_ts = timestamp;
    in_count++;
    if (in_count < N_IN_FRAMES) {
        return;
    }
    in_count = 0;

    nout = asrc_process((int *)in_block, (int *)out_block, fs_ratio, ctrl);
    if (nout > MAX_OUT_FRAMES) {
        nout = MAX_OUT_FRAMES;
    }
    if (nout > 0) {
        int ts = asrc_timestamp_interpolation(last_ts, &ctrl[0], INTERP_TICKS);
        int32_t error = asynchronous_fifo_producer_put(fifo, out_block, (int)nout, ts);
        fs_ratio = ((uint64_t)ideal_fs_ratio << 32)
                 + (int64_t)error * (int64_t)ideal_fs_ratio;
    }
}

void spdif_asrc_output(int32_t *left, int32_t *right, int32_t timestamp)
{
    int32_t frame[8];

    asynchronous_fifo_consumer_get(fifo, frame, timestamp);
    *left = frame[0];
    *right = frame[1];
}

/* ============================================================================
 * Narrowband 1 kHz + Wideband 384 kHz ADC Current Calibration Analyzer
 * 480-sample Hann-windowed 3-bin DFT (bins 9,10,11 @ 48 kHz = 900/1000/1100 Hz)
 * averaged over 100 blocks (1.000 s). Immune to Class-D HF ripple, DC, 50 Hz.
 * ============================================================================ */
#include <stdio.h>

#define CAL_N      480
#define CAL_BLOCKS 100
#define CAL_FS     48000.0
#define CAL_PI     3.14159265358979323846
#define CAL_Q31    2147483648.0

static double cal_sin(double x)
{
    /* Range reduce to [-pi, pi] then 7-term Taylor (accurate to < 1e-13). */
    while (x > CAL_PI)  x -= 2.0 * CAL_PI;
    while (x < -CAL_PI) x += 2.0 * CAL_PI;
    double x2 = x * x;
    double term = x;
    double sum = x;
    for (int k = 1; k <= 8; k++) {
        term = -term * x2 / (double)((2 * k) * (2 * k + 1));
        sum += term;
    }
    return sum;
}

static double cal_cos(double x) { return cal_sin(x + 0.5 * CAL_PI); }

static double cal_sqrt(double v)
{
    if (v <= 0.0) return 0.0;
    double x = v > 1.0 ? v * 0.5 : 1.0;
    for (int i = 0; i < 40; i++) {
        x = 0.5 * (x + v / x);
    }
    return x;
}

static double cal_log10(double v)
{
    if (v <= 1e-30) return -300.0;
    int e = 0;
    while (v >= 2.0) { v *= 0.5; e++; }
    while (v < 0.5)  { v *= 2.0; e--; }
    double y = (v - 1.0) / (v + 1.0);
    double y2 = y * y;
    double ln_v = 0.0;
    double p = y;
    for (int k = 1; k <= 15; k += 2) {
        ln_v += p / (double)k;
        p *= y2;
    }
    ln_v *= 2.0;
    return (ln_v + (double)e * 0.69314718055994530942) * 0.43429448190325182765;
}

static int32_t c_tab_q15[3][CAL_N];
static int32_t s_tab_q15[3][CAL_N];

typedef struct {
    int64_t re[3], im[3];
    int64_t blk_sum;
    int64_t blk_sq;
    /* 1-second accumulators across CAL_BLOCKS */
    double f_sum;
    double amp_sq_sum;
    double dc_sum;
    double rms48_sq_sum;
    uint64_t wb_sq_sum;
    unsigned pk_max;
} cal_ch_t;

static cal_ch_t cal_ch[2];
static int cal_idx = 0;
static int cal_blk = 0;
static int cal_sec = 0;

void adc_cal_init(void)
{
    for (int n = 0; n < CAL_N; n++) {
        double w = 0.5 * (1.0 - cal_cos(2.0 * CAL_PI * (double)n / (double)CAL_N));
        for (int b = 0; b < 3; b++) {
            double k = (double)(9 + b); /* bins 9, 10, 11 -> 900, 1000, 1100 Hz */
            double ph = 2.0 * CAL_PI * k * (double)n / (double)CAL_N;
            c_tab_q15[b][n] = (int32_t)(w * cal_cos(ph) * 32768.0);
            s_tab_q15[b][n] = (int32_t)(w * cal_sin(ph) * 32768.0);
        }
    }
    for (int ch = 0; ch < 2; ch++) {
        cal_ch_t *c = &cal_ch[ch];
        for (int b = 0; b < 3; b++) { c->re[b] = 0; c->im[b] = 0; }
        c->blk_sum = 0; c->blk_sq = 0;
        c->f_sum = 0.0; c->amp_sq_sum = 0.0;
        c->dc_sum = 0.0; c->rms48_sq_sum = 0.0;
        c->wb_sq_sum = 0; c->pk_max = 0;
    }
    cal_idx = 0;
    cal_blk = 0;
    cal_sec = 0;
}

static void cal_finish_block(cal_ch_t *c)
{
    double mag[3];
    const double dft_scale = 1.0 / (CAL_Q31 * 32768.0);
    for (int b = 0; b < 3; b++) {
        double dr = (double)c->re[b] * dft_scale;
        double di = (double)c->im[b] * dft_scale;
        mag[b] = cal_sqrt(dr * dr + di * di);
        c->re[b] = 0;
        c->im[b] = 0;
    }
    /* Find peak among bins 9, 10, 11 and use exact Hann 2-bin formula */
    int k0 = 1;
    if (mag[0] > mag[k0]) k0 = 0;
    if (mag[2] > mag[k0]) k0 = 2;
    int dir = 0;
    double r = 0.0;
    if (k0 == 1) {
        if (mag[2] >= mag[0]) { dir = +1; r = (mag[1] > 1e-18) ? (mag[2] / mag[1]) : 0.0; }
        else                  { dir = -1; r = (mag[1] > 1e-18) ? (mag[0] / mag[1]) : 0.0; }
    } else if (k0 == 0) {
        dir = +1; r = (mag[0] > 1e-18) ? (mag[1] / mag[0]) : 0.0;
    } else {
        dir = -1; r = (mag[2] > 1e-18) ? (mag[1] / mag[2]) : 0.0;
    }
    double delta = (double)dir * (2.0 * r - 1.0) / (r + 1.0);
    if (delta > 0.5) delta = 0.5;
    if (delta < -0.5) delta = -0.5;
    double freq = ((double)(9 + k0) + delta) * (CAL_FS / (double)CAL_N);

    double corr = 1.0;
    double ad = delta < 0.0 ? -delta : delta;
    if (ad > 1e-6) {
        corr = (CAL_PI * ad * (1.0 - ad * ad)) / cal_sin(CAL_PI * ad);
    }
    /* Exact 8-sample boxcar gain at freq (384 kHz -> 48 kHz) */
    double box_g = cal_sin(CAL_PI * freq * 8.0 / 384000.0)
                 / (8.0 * cal_sin(CAL_PI * freq / 384000.0));
    double amp_pk = (2.0 * mag[k0] / (0.5 * (double)CAL_N)) * corr / box_g;
    double amp_rms = amp_pk * 0.70710678118654752440;

    double mean = ((double)c->blk_sum / (double)CAL_N) / CAL_Q31;
    /* blk_sq accumulates (ch_q31 >> 15)^2 -> full scale = 65536 */
    double ms   = ((double)c->blk_sq / (double)CAL_N) / (65536.0 * 65536.0);
    double var  = ms - mean * mean;
    if (var < 0.0) var = 0.0;

    c->f_sum += freq;
    c->amp_sq_sum += amp_rms * amp_rms;
    c->dc_sum += mean;
    c->rms48_sq_sum += var;
    c->blk_sum = 0;
    c->blk_sq = 0;
}

void adc_cal_push(int32_t ch1_q31, int32_t ch2_q31,
                  unsigned pk1, unsigned pk2,
                  unsigned wb1, unsigned wb2)
{
    int32_t x[2] = { ch1_q31, ch2_q31 };
    unsigned pk[2] = { pk1, pk2 };
    unsigned wb[2] = { wb1, wb2 };

    for (int ch = 0; ch < 2; ch++) {
        cal_ch_t *c = &cal_ch[ch];
        int64_t v = (int64_t)x[ch];
        c->re[0] += v * (int64_t)c_tab_q15[0][cal_idx];
        c->im[0] -= v * (int64_t)s_tab_q15[0][cal_idx];
        c->re[1] += v * (int64_t)c_tab_q15[1][cal_idx];
        c->im[1] -= v * (int64_t)s_tab_q15[1][cal_idx];
        c->re[2] += v * (int64_t)c_tab_q15[2][cal_idx];
        c->im[2] -= v * (int64_t)s_tab_q15[2][cal_idx];
        c->blk_sum += v;
        int64_t vs = (int64_t)(x[ch] >> 15);
        c->blk_sq  += vs * vs;
        if (pk[ch] > c->pk_max) c->pk_max = pk[ch];
        c->wb_sq_sum += (uint64_t)wb[ch];
    }

    cal_idx++;
    if (cal_idx < CAL_N) return;
    cal_idx = 0;

    cal_finish_block(&cal_ch[0]);
    cal_finish_block(&cal_ch[1]);
    cal_blk++;
    if (cal_blk < CAL_BLOCKS) return;
    cal_blk = 0;
    cal_sec++;

    printf("\n--- ADC CAL #%d (1.000 s avg, 384 kHz, PGA +30 dB) ---\n", cal_sec);
    for (int ch = 0; ch < 2; ch++) {
        cal_ch_t *c = &cal_ch[ch];
        double f_hz   = c->f_sum / (double)CAL_BLOCKS;
        double rms1k  = cal_sqrt(c->amp_sq_sum / (double)CAL_BLOCKS);
        double dc     = c->dc_sum / (double)CAL_BLOCKS;
        double rms48  = cal_sqrt(c->rms48_sq_sum / (double)CAL_BLOCKS);
        double wb_var = ((double)c->wb_sq_sum / (16384.0 * 16384.0 * (double)(CAL_N * CAL_BLOCKS * 8))) - dc * dc;
        if (wb_var < 0.0) wb_var = 0.0;
        double rms384 = cal_sqrt(wb_var);
        double pk_fs  = (double)c->pk_max / CAL_Q31;

        double db1k  = 20.0 * cal_log10(rms1k);
        double db48  = 20.0 * cal_log10(rms48);
        double db384 = 20.0 * cal_log10(rms384);
        double dbpk  = 20.0 * cal_log10(pk_fs);
        double q31_1k = rms1k * CAL_Q31;

        printf("CH%d: f=%.2f Hz | 1kHz_RMS=%.7f FS (%.2f dBFS, %.0f Q31) | 48k_RMS=%.2f dBFS | 384k_RMS=%.2f dBFS | Peak=%.2f dBFS | DC=%+.6f FS\n",
               ch + 1, f_hz, rms1k, db1k, q31_1k, db48, db384, dbpk, dc);

        c->f_sum = 0.0; c->amp_sq_sum = 0.0;
        c->dc_sum = 0.0; c->rms48_sq_sum = 0.0;
        c->wb_sq_sum = 0; c->pk_max = 0;
    }
    fflush(stdout);
}
