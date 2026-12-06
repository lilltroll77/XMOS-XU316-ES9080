#ifndef SPDIF_PATHS_H_
#define SPDIF_PATHS_H_

#include <xccompat.h>

/* Parked S/PDIF paths. The running program uses audio_rx() instead. */
void spdif_forward(streaming_chanend_t c_rx, streaming_chanend_t c_out);
void spdif_collect(streaming_chanend_t c_in);
void spdif_bypass(streaming_chanend_t c_audio);

#endif
