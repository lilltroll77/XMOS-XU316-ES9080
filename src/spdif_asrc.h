#ifndef SPDIF_ASRC_H_
#define SPDIF_ASRC_H_

#include <stdint.h>
#include <xccompat.h>

/* 48 kHz S/PDIF to 192 kHz. The DAC repeats each frame once to reach
   384 kHz. ASRC, the async FIFO producer and the FIFO consumer all use
   the XS3 VPU, so call every function here from the same thread. */
void spdif_asrc_init(void);
void spdif_asrc_input(int32_t left, int32_t right, int32_t timestamp);
void spdif_asrc_output(REFERENCE_PARAM(int32_t, left),
                       REFERENCE_PARAM(int32_t, right),
                       int32_t timestamp);

void adc_cal_init(void);
void adc_cal_push(int32_t ch1_q31, int32_t ch2_q31,
                  unsigned pk1, unsigned pk2,
                  unsigned wb1, unsigned wb2);

#endif
