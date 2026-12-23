// spec_core.h — Averaged power spectrum and per-bin occupancy of 40 MS/s I/Q. Pure core, no ESP headers.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SPEC_FFT_N 128

typedef struct {
    float    sum[SPEC_FFT_N];      // power sum per FFT bin, DC in the middle
    uint16_t busy[SPEC_FFT_N];     // segments whose 16-bin (5 MHz) neighbourhood average reached thr[]
    float    thr[SPEC_FFT_N];
    uint16_t nseg, nseg_thr;       // all segments; segments counted against thr
    bool     has_thr;
} spec_acc_t;

void  spec_acc_init(spec_acc_t *a);
// Hann window, 50 % overlap, mean removed per block. n (complex samples in iq: I,Q,I,Q) is at least
// SPEC_FFT_N. Not reentrant before the first call returned (it builds the tables).
// The power of iq counts `scale` times: captures at different gains add up in one unit.
void  spec_acc_add(spec_acc_t *a, const int16_t *iq, size_t n, float scale);
// Sets thr to `factor` times the 25th percentile of the averages so far, or to `cap` if that is lower (0: no
// cap), and returns the uncapped value. Later segments count into busy[]. The cap is a quieter capture's
// threshold: a signal that fills its own capture cannot be told from noise by that capture alone.
float spec_acc_set_thr(spec_acc_t *a, float factor, float cap);
float spec_acc_avg(const spec_acc_t *a, int bin);
float spec_acc_occupancy(const spec_acc_t *a, int bin);   // 0..1, 0 without a threshold
