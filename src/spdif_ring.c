#include "spdif_ring.h"

/* 64 stereo frames. During DAC init the collector fills this and then
   drops the newest frame, so spdif_rx never blocks on the channel. */
#define RING_DEPTH 64
#define RING_MASK  (RING_DEPTH - 1)

static int32_t ring_left[RING_DEPTH];
static int32_t ring_right[RING_DEPTH];
static int32_t ring_ts[RING_DEPTH];
static volatile unsigned write_idx;
static volatile unsigned read_idx;

void spdif_ring_push(int32_t left, int32_t right, int32_t timestamp)
{
    unsigned w = write_idx;
    unsigned next = (w + 1) & RING_MASK;

    if (next == read_idx) {
        return;
    }

    ring_left[w] = left;
    ring_right[w] = right;
    ring_ts[w] = timestamp;
    asm volatile("" ::: "memory");
    write_idx = next;
}

int spdif_ring_pop(int32_t *left, int32_t *right, int32_t *timestamp)
{
    unsigned r = read_idx;

    if (r == write_idx) {
        return 0;
    }

    asm volatile("" ::: "memory");
    *left = ring_left[r];
    *right = ring_right[r];
    *timestamp = ring_ts[r];
    asm volatile("" ::: "memory");
    read_idx = (r + 1) & RING_MASK;
    return 1;
}
