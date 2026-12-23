// vtx_core.c — See vtx_core.h.

#include "vtx_core.h"

#include <stdlib.h>
#include "spec_core.h"

#define BIN_KHZ     (40000.0f / SPEC_FFT_N)
#define CHANNELS    16          // of 2 MHz, from 16 MHz below the tuned frequency
#define HALF_KHZ    16000
#define SPAN        4           // bins to each side of the peak that make up its centre
#define LEAST       0.79f       // the lowest power sdr_spec.c can report: a floor below it is no floor
#define ABOVE_FLOOR 63.1f       // 18 dB
#define ABOVE_SIDES 15.85f      // 12 dB, 4 MHz to each side: a Wi-Fi signal is as strong there

#define DC_KHZ      1000        // closer to the tuned frequency the leakage filter bends the centre
#define EDGE_KHZ    12000
#define BETWEEN_KHZ 300         // this far from a whole MHz, or more
#define BETWEEN_MIN 4           // bursts over the kept sweeps
#define BETWEEN_PCT 40          // of the bursts with a signal
#define HITS_PER_PAIR 4         // a link that is met twice in a row less often than this leaves too soon

const uint16_t fhss_at_us[FHSS_BURSTS] = {
    0, 3400, 7600, 11500, 16400, 24400, 30600, 35400, 42000, 47900, 52500, 56600, 60000, 63600,
};

bool fhss_peak(const float *psd, int *khz, float *power)
{
    float top[CHANNELS], sorted[CHANNELS];
    int at[CHANNELS] = {0};
    for (int c = 0; c < CHANNELS; c++) top[c] = LEAST;
    for (int i = 0; i < SPEC_FFT_N; i++) {
        float f = (float)(i - SPEC_FFT_N / 2) * BIN_KHZ + HALF_KHZ;
        if (f < 0.0f || f >= 2.0f * HALF_KHZ) continue;
        int c = (int)(f / 2000.0f);
        if (psd[i] > top[c]) { top[c] = psd[i]; at[c] = i; }
    }
    for (int c = 0; c < CHANNELS; c++) {
        int j = c;
        for (; j > 0 && sorted[j - 1] > top[c]; j--) sorted[j] = sorted[j - 1];
        sorted[j] = top[c];
    }
    float floor = sorted[CHANNELS / 2];

    int pk = 2;                              // 2..13, so that both sides are in bounds
    for (int c = 3; c < CHANNELS - 2; c++) if (top[c] > top[pk]) pk = c;
    if (top[pk] < ABOVE_FLOOR * floor || top[pk] < ABOVE_SIDES * top[pk - 2] ||
        top[pk] < ABOVE_SIDES * top[pk + 2]) return false;

    float sum = 0.0f, moment = 0.0f;
    for (int i = at[pk] - SPAN; i <= at[pk] + SPAN; i++) {
        float p = psd[i] > floor ? psd[i] - floor : 0.0f;
        sum += p;
        moment += p * (float)(i - SPEC_FFT_N / 2);
    }
    *khz = (int)(moment / sum * BIN_KHZ);
    *power = top[pk];
    return true;
}

void fhss_begin(fhss_t *f)
{
    f->sweep = (uint8_t)((f->sweep + 1) % FHSS_SWEEPS);
    f->seen[f->sweep] = 0;
    f->hits[f->sweep] = f->pairs[f->sweep] = f->between[f->sweep] = 0;
    f->prev = -1;
}

void fhss_no_burst(fhss_t *f)
{
    f->prev = -1;
}

// Two things tell ELRS from Bluetooth. ELRS stays 8 to 40 ms on a channel; Bluetooth Classic leaves after one
// packet, but a BLE connection can stay as long. And all Bluetooth channels, and those of Zigbee, are centred on
// a whole MHz, those of ELRS 0.4 MHz above one (FHSS.cpp: 80 channels from 2400.4 to 2479.4 MHz). A burst shows
// only a piece of a LoRa chirp, up to 0.4 MHz off that centre, so not every one lies between.
bool fhss_burst(fhss_t *f, int khz)
{
    if (abs(khz) < DC_KHZ || abs(khz) >= EDGE_KHZ) {
        f->prev = -1;
        return false;
    }
    int ch = (khz + HALF_KHZ) / 2000, off = abs(khz) % 1000;
    bool same = ch == f->prev;
    if (same) {
        f->seen[f->sweep] |= (uint16_t)(1u << ch);
        f->pairs[f->sweep]++;
    }
    f->hits[f->sweep]++;
    f->between[f->sweep] += off >= BETWEEN_KHZ && off <= 1000 - BETWEEN_KHZ;
    f->prev = (int8_t)ch;
    return same;
}

bool fhss_found(const fhss_t *f)
{
    uint16_t all = 0;
    int hits = 0, pairs = 0, between = 0;
    for (int i = 0; i < FHSS_SWEEPS; i++) {
        all |= f->seen[i];
        hits += f->hits[i];
        pairs += f->pairs[i];
        between += f->between[i];
    }
    return f->seen[f->sweep] && __builtin_popcount(all) >= FHSS_CHANNELS && hits <= HITS_PER_PAIR * pairs &&
           between >= BETWEEN_MIN && between * 100 >= BETWEEN_PCT * hits;
}

bool spot_steady(uint8_t *run, bool loud)
{
    if (!loud) *run = 0;
    else if (*run < SPOT_SWEEPS) (*run)++;
    return *run == SPOT_SWEEPS;
}
