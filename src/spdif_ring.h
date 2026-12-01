#ifndef SPDIF_RING_H_
#define SPDIF_RING_H_

#include <stdint.h>
#include <xccompat.h>

/* Single-producer, single-consumer ring. The body is C so two XC tasks
   can share it without a parallel-usage error. */
void spdif_ring_push(int32_t left, int32_t right, int32_t timestamp);
int spdif_ring_pop(REFERENCE_PARAM(int32_t, left),
                   REFERENCE_PARAM(int32_t, right),
                   REFERENCE_PARAM(int32_t, timestamp));

#endif
