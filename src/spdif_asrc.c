#include <string.h>
#include <stdint.h>

#include "src.h"
#include "asynchronous_fifo.h"
#include "asrc_timestamp_interpolation.h"
#include "spdif_asrc.h"
#include "audio_fs.h"

#define N_CHANNELS     2
#define N_IN_FRAMES    4
/* 100 MHz reference ticks per sample. The library call wants ticks, not Hertz. */
#if (FS == 96000) || (FS == 96)
#define ASRC_FS_CODE   FS_CODE_96
#define INTERP_TICKS   1042
#else
/* Not called while main plays the sine generator. */
#define ASRC_FS_CODE   FS_CODE_48
#define INTERP_TICKS   2083
#endif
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

    nominal = asrc_init(ASRC_FS_CODE, ASRC_FS_CODE, ctrl, N_CHANNELS, N_IN_FRAMES, OFF);
    ideal_fs_ratio = (int32_t)((nominal + ((uint64_t)1 << 31)) >> 32);
    fs_ratio = nominal;

    fifo = (asynchronous_fifo_t *)fifo_storage;
    asynchronous_fifo_init(fifo, N_CHANNELS, FIFO_DEPTH);
    asynchronous_fifo_init_PID_fs_codes(fifo, ASRC_FS_CODE, ASRC_FS_CODE);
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
