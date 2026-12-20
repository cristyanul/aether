#include "chan_plan.h"

// 2.4 GHz: channels 1..13 (US uses 1..11; 12/13 exist elsewhere and real scans
// occasionally probe them). 5 GHz: the widely-scanned UNII-1 (36/40/44/48) and
// UNII-3 (149/153/157/161) channels a real dual-band device visits.
static const uint8_t BAND_24[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
static const uint8_t BAND_5[]  = {36, 40, 44, 48, 149, 153, 157, 161};

size_t chan_plan_get(uint8_t *out, size_t max, int include_5ghz)
{
    size_t n = 0;
    for (size_t i = 0; i < sizeof(BAND_24) && n < max; i++) out[n++] = BAND_24[i];
    if (include_5ghz)
        for (size_t i = 0; i < sizeof(BAND_5) && n < max; i++) out[n++] = BAND_5[i];
    return n;
}
