#include <stdint.h>
#include <timer.h>
#include <spdif.h>
#include "spdif_ring.h"
#include "spdif_paths.h"

/* Pair a left and a right S/PDIF subframe and forward them with a
   100 MHz timestamp. index 0 is left, index 1 is right. */
void spdif_forward(streaming chanend c_rx, streaming chanend c_out)
{
    int32_t sample;
    size_t index;
    int32_t left = 0;
    timer tmr;

    while (1) {
        select {
        case spdif_rx_sample(c_rx, sample, index):
            if (index == 0) {
                left = SPDIF_RX_EXTRACT_SAMPLE(sample);
            } else {
                int ts;
                tmr :> ts;
                c_out <: left;
                c_out <: (int32_t)SPDIF_RX_EXTRACT_SAMPLE(sample);
                c_out <: ts;
            }
            break;
        }
    }
}

void spdif_collect(streaming chanend c_in)
{
    while (1) {
        int32_t left;
        int32_t right;
        int32_t timestamp;
        c_in :> left;
        c_in :> right;
        c_in :> timestamp;
        spdif_ring_push(left, right, timestamp);
    }
}

/* One 48 kHz S/PDIF pair, forwarded unchanged. No ASRC. */
void spdif_bypass(streaming chanend c_audio)
{
    timer pause;

    while (1) {
        int32_t left;
        int32_t right;
        int32_t timestamp;
        unsigned now;
        if (!spdif_ring_pop(left, right, timestamp)) {
            pause :> now;
            pause when timerafter(now + 1000) :> void;
            continue;
        }
        c_audio <: left;
        c_audio <: right;
    }
}
