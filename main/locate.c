// Pure coarse RSSI localization. No FreeRTOS/esp_* — host-tested (see
// test/locate_test.c). Uses libm (pow) for the path-loss model.
#include "locate.h"
#include <math.h>

#define PATH_LOSS_N 2.5   // indoor-ish log-distance exponent

int locate_distance_dm(int8_t rssi, int8_t tx_ref_dbm)
{
    // RSSI = tx_ref - 10*n*log10(d_m)  =>  d_m = 10^((tx_ref - rssi)/(10n))
    double d_m = pow(10.0, ((double)tx_ref_dbm - (double)rssi) / (10.0 * PATH_LOSS_N));
    double dm  = d_m * 10.0;                 // decimetres
    if (dm < 1.0)     dm = 1.0;
    if (dm > 20000.0) dm = 20000.0;
    return (int)(dm + 0.5);
}

int locate_closest(const int8_t *rssis, int n)
{
    if (!rssis || n <= 0) return -1;
    int best = 0;
    for (int i = 1; i < n; i++) if (rssis[i] > rssis[best]) best = i;
    return best;
}
