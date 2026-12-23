// vtx_core.c — See vtx_core.h.

#include "vtx_core.h"

const uint16_t fhss_at_us[FHSS_BURSTS] = {
    0, 3800, 7300, 11400, 16600, 21900, 26300, 31600, 37000, 40200, 44700, 48100,
};

void fhss_begin(fhss_t *f)
{
    f->sweep = (uint8_t)((f->sweep + 1) % FHSS_SWEEPS);
    f->seen[f->sweep] = 0;
    f->prev = -1;
}

// ELRS stays 8 to 40 ms on a channel. Bluetooth hops too, but leaves a channel after one packet, so the next
// burst finds it elsewhere.
bool fhss_burst(fhss_t *f, int ch)
{
    bool same = ch >= 0 && ch == f->prev;
    if (same) f->seen[f->sweep] |= (uint16_t)(1u << ch);
    f->prev = (int8_t)ch;
    return same;
}

bool fhss_found(const fhss_t *f)
{
    uint16_t all = 0;
    for (int i = 0; i < FHSS_SWEEPS; i++) all |= f->seen[i];
    return f->seen[f->sweep] && __builtin_popcount(all) >= FHSS_CHANNELS;
}

bool spot_steady(uint8_t *run, bool loud)
{
    if (!loud) *run = 0;
    else if (*run < SPOT_SWEEPS) (*run)++;
    return *run == SPOT_SWEEPS;
}
