#ifndef SPDIF_SSRC_H_
#define SPDIF_SSRC_H_

#include <stdint.h>

/* Synchronous 48 kHz to 192 kHz. Exactly four output frames per input
   frame once a block of four input pairs has been collected. No ratio
   and no second clock: the 192 kHz stream stays locked to S/PDIF. */
void spdif_ssrc_init(void);

/* Returns the number of stereo frames written to out_left/out_right.
   Zero until four input pairs have arrived. */
unsigned spdif_ssrc_push(int32_t left, int32_t right,
                         int32_t out_left[], int32_t out_right[],
                         unsigned max_out);

#endif
