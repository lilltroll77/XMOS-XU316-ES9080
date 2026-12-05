#include <string.h>
#include <stdint.h>

#include "src.h"
#include "spdif_ssrc.h"

#define SSRC_CH       2
#define SSRC_N_IN     4
#define SSRC_MAX_OUT  32
/* One inter-stage buffer per channel. The library steps it by the
   channel count, so the depth follows the SSRC test's stack macro. */
#define SSRC_STACK    (SSRC_CH * 4 * SSRC_N_IN)

static ssrc_state_t state[SSRC_CH];
static ssrc_ctrl_t ctrl[SSRC_CH];
static int stack[SSRC_CH][SSRC_STACK];
static int in_block[SSRC_N_IN * SSRC_CH];
static int out_block[SSRC_MAX_OUT * SSRC_CH];
static unsigned in_count;

void spdif_ssrc_init(void)
{
    unsigned i;

    memset(state, 0, sizeof(state));
    memset(ctrl, 0, sizeof(ctrl));
    memset(stack, 0, sizeof(stack));
    memset(in_block, 0, sizeof(in_block));
    in_count = 0;

    for (i = 0; i < SSRC_CH; i++) {
        ctrl[i].psState = &state[i];
        ctrl[i].piStack = stack[i];
    }
    ssrc_init(FS_CODE_48, FS_CODE_192, ctrl, SSRC_CH, SSRC_N_IN, OFF);
}

unsigned spdif_ssrc_push(int32_t left, int32_t right,
                         int32_t out_left[], int32_t out_right[],
                         unsigned max_out)
{
    unsigned nout;
    unsigned i;
    unsigned base = in_count * SSRC_CH;

    in_block[base] = left;
    in_block[base + 1] = right;
    in_count++;
    if (in_count < SSRC_N_IN) {
        return 0;
    }
    in_count = 0;

    nout = ssrc_process(in_block, out_block, ctrl);
    if (nout > max_out) {
        nout = max_out;
    }
    if (nout > SSRC_MAX_OUT) {
        nout = SSRC_MAX_OUT;
    }
    for (i = 0; i < nout; i++) {
        out_left[i] = out_block[i * SSRC_CH];
        out_right[i] = out_block[i * SSRC_CH + 1];
    }
    return nout;
}
